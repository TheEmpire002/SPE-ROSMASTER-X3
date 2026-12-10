"""Central settings.

Every value you might want to adjust while experimenting lives here -- not
scattered across the code. Anyone tuning the driving behavior only needs to
open this file.
"""

import os
from pathlib import Path

TELEGRAM_SECRETS_PATH = Path(__file__).resolve().parents[2] / "telegram-secrets.json"
TELEGRAM_TIMEOUT_S = 5.0
TELEGRAM_MAX_MESSAGE_UTF16 = 4096
# telegram's limit for photo captions (characters)
TELEGRAM_MAX_CAPTION = 1024
TELEGRAM_POLL_TIMEOUT_S = 25
TELEGRAM_POLL_ERROR_DELAY_S = 5.0
TELEGRAM_STATE_PATH = Path.home() / ".rosmaster" / "telegram-state.json"
TELEGRAM_COMMAND_POLL_S = 2.0
TELEGRAM_PAUSE_COMMAND = "/pause"
TELEGRAM_RESUME_COMMAND = "/resume"
TELEGRAM_STATUS_COMMAND = "/status"
# map png (mapping/map_image.py): small maps are scaled up by whole cells
# until the longer side reaches about this size, telegram shrinks larger ones
MAP_IMAGE_TARGET_PX = 1200
MAP_IMAGE_MAX_SCALE = 8
# healthbot help report: the fall detector's room is named when the person
# lies within this distance (m) of its point (a room is a few metres across)
TELEGRAM_HELP_ROOM_RADIUS_M = 3.0
# the help map also draws the way from the start of the map (usually the
# door) to the person; a person lying against a wall sits in an obstacle
# cell, so the goal may move this far (m) to the nearest drivable cell
TELEGRAM_HELP_MAP_WAY = True
TELEGRAM_HELP_WAY_SNAP_M = 1.0

# --- Serial connection to the expansion board --------------------------------

# The port name differs depending on the image. Which one is right for you is
# shown by `python scripts/check_hardware.py`. None = Rosmaster_Lib searches
# by itself.
SERIAL_PORT: str | None = None

# Back channel from the expansion board (battery voltage, IMU, encoders).
#
# For this, Rosmaster_Lib starts a thread that continuously reads from the
# serial port. If a second program reads from the same port, this thread dies
# with "device reports readiness to read but returned no data". Driving
# still works -- only the readings are missing.
#
# If you cannot resolve the conflict right away, switch this off: we do not
# use the data anywhere yet. The proper fix remains to stop the second
# program (see docs/hardware.md).
TELEMETRY_ENABLED = True

# --- Reconnecting after USB dropouts ------------------------------------------

# If the 5 V supply on the USB hub dips briefly (weak battery, motors and
# camera drawing current at the same time), board, lidar and camera
# disconnect and shortly afterwards reappear under new numbers. The server
# notices this and reconnects -- the robot stands still meanwhile.

# How often to check whether the connection to the board is still up.
RECONNECT_CHECK_S = 1.0

# Interval between retries: starts short and doubles up to the maximum as
# long as the device does not reappear.
RECONNECT_MIN_S = 1.0
RECONNECT_MAX_S = 30.0

# If the lidar drops out again within this time after reconnecting, the wait
# does not start over but keeps growing. Otherwise its motor restarts every
# few seconds and keeps the USB dropouts going.
LIDAR_STABLE_S = 60.0

# If no new camera frame arrives for this long, the camera is reopened.
# The wait in between grows with every failure: if starting up the camera is
# itself what triggers the voltage dip, retrying quickly would restart the
# whole hub over and over.
CAMERA_REOPEN_S = 5.0
CAMERA_REOPEN_MAX_S = 120.0

# --- Driving -------------------------------------------------------------------

# Upper limits. The watchdog clamps every incoming command to these, no
# matter what the app sends. The app fetches these values when it connects
# -- so they only need to be set here, not additionally in the browser.
#
# NOTE: The chassis manages about 1 m/s, and the expansion board clamps
# internally to its own range. Values above that do not change the actual
# speed -- the app then shows more than the robot actually drives.
MAX_SPEED_X = 1.0      # m/s  forward / backward
MAX_SPEED_Y = 1.0      # m/s  sideways (mecanum)
MAX_SPEED_OMEGA = 3.0  # rad/s  turning

# Additional upper limit for everything the robot decides by itself
# (following, exploring, homing). The individual modes have their own,
# usually lower values -- this limit only catches calculation errors, so
# that no autonomous mode ever drives faster than the lidar can see
# obstacles in time (7.5 revolutions/s, plus braking distance). Manual
# control is exempt; MAX_SPEED_* applies to it.
AUTONOMOUS_MAX_SPEED = 0.35        # m/s   vx and vy
AUTONOMOUS_MAX_OMEGA = 1.2         # rad/s

# Battery almost empty: autonomous modes drive slower. Under load the
# voltage dips further, and that is exactly when the USB hub on the X3
# resets -- at half speed the drive draws much less current.
# Factor on AUTONOMOUS_MAX_SPEED once the battery is below BATTERY_WARN_V.
AUTONOMOUS_BATTERY_FACTOR = 0.5

# Last brake for all autonomous commands in the watchdog: the drive guard
# (safety/drive_guard.py, values GUARD_* further down). The modes stop
# earlier on their own; this catches what they miss. Until 03.11. this was
# AutonomSchutz (a strip in the direction of travel, without rotation), see
# E10.
AUTONOMOUS_GUARD_ACTIVE = True

# --- Safety ----------------------------------------------------------------------

# If no new drive command arrives within this time, the robot stops.
# Protects against WiFi loss, a closed browser tab and app crashes.
# Too short = jerky driving, too long = robot keeps driving uncontrolled.
COMMAND_TIMEOUT_S = 0.5

# Drive priority with several open apps: every app sends "vx=0" ten times
# per second even when idle. While one was steering, the zeros of the other
# came in between, and it drove stuttering at half speed (03.11., two
# devices; only noticed after following, because the interaction discards
# zeros anyway). For this long (s) after the last real drive command, zeros
# only count from the device that is currently steering. "stop" always
# works, from any device.
DRIVE_PRIORITY_S = 0.5

# Interval at which the watchdog checks. Must be well below the timeout.
WATCHDOG_INTERVAL_S = 0.1

# Acceleration and braking ramp. Without it, every drive command hits the
# motors unramped: when following and with gestures the command switches
# between driving and holding at 20 Hz, the motors draw a current surge each
# time, the voltage dips and the USB hub resets (see sensor check 28.10.:
# resets only under motor load). The ramp limits how fast vx/vy/omega may
# change per second.
#
# Braking may be faster than accelerating -- stopping in front of an
# obstacle matters more than a smooth start. watchdog.stop() (emergency
# stop, timeout, abort) always bypasses the ramp and stops immediately.
RAMP_ACTIVE = True
RAMP_ACCEL_XY = 0.8       # m/s²   0 -> 0.3 m/s in just under 0.4 s
RAMP_BRAKE_XY = 2.0        # m/s²   0.3 m/s -> 0 in 0.15 s (about 2 cm distance)
RAMP_ACCEL_OMEGA = 3.0    # rad/s²
RAMP_BRAKE_OMEGA = 6.0     # rad/s²
# Longest time step the ramp takes at once. After a pause (robot was
# standing, first command in a long time) the whole pause would otherwise
# count as "time to accelerate" and the command would jump after all.
RAMP_DT_MAX_S = 0.1

# --- Server --------------------------------------------------------------------

# 0.0.0.0 = reachable from the whole WiFi (needed so the phone can connect).
HOST = "0.0.0.0"
PORT = 8000

# Additionally the same app over HTTPS (0 = off). Browsers only allow the
# microphone on secure pages, so not under http://10.42.0.62:8000 -- the
# announcement from the phone needs https://10.42.0.62:8443. The server
# creates the certificate itself on first start (openssl); the browser warns
# once because nobody has signed it.
HTTPS_PORT = 8443
HTTPS_FOLDER = "~/.rosmaster/https"

# Interval at which the robot sends status messages to the app on its own.
STATUS_INTERVAL_S = 0.5

# How long the server waits for open connections when shutting down
# (Ctrl+C). The camera stream never ends by itself: without a limit, uvicorn
# waited forever on 28.10., and the cleanup (motors off, stop lidar) never
# even started.
SHUTDOWN_TIMEOUT_S = 3

# --- Lidar ---------------------------------------------------------------------

LIDAR_ENABLED = True

# Fixed device path from the udev rule. Do not use /dev/ttyUSB0: the
# expansion board is on the same bus and the numbers can swap.
LIDAR_PORT = "/dev/rplidar"
LIDAR_BAUDRATE = 115200

# Mounting orientation: by how many degrees the lidar's 0° direction deviates
# from "front" (camera). On the X3 it is mounted rotated by 90° -- without
# correction, front appeared on the left in the app, and both the obstacle
# stop and localization looked in the wrong direction. To check: hold a hand
# in front of the camera, it must appear at the top in the app. If it appears
# at the bottom instead, add 180.
LIDAR_ANGLE_OFFSET_DEG = -90.0

# Points outside these limits are discarded. Too close is usually parts of
# the robot itself, too far is noise.
LIDAR_MIN_M = 0.15
LIDAR_MAX_M = 8.0

# read the measurement stream in blocks and parse it here instead of the
# rplidar library's per-point reads: those fell behind the stream by about 1 %,
# so every ~30 s its 3000-byte buffer limit restarted the scan and the robot
# was blind for ~2 s (robot log 09.12.: guard stops, pose jumps, map frozen).
# False: the library's iter_scans as before
LIDAR_BULK_READ = True
# bytes per read (5 per measurement, the A1 sends ~10 kB/s): ~50 ms
LIDAR_READ_CHUNK_BYTES = 500
# no complete revolution within this time: the lidar counts as failed (the
# service then reconnects)
LIDAR_READ_TIMEOUT_S = 3.0
# revolutions with fewer points are fragments (spin-up, resync)
LIDAR_MIN_SCAN_POINTS = 60
# log skipped old revolutions at most this often (s)
LIDAR_SKIP_LOG_S = 60.0

# --- Lidar-based localization -------------------------------------------------

# Only within this distance of the starting point is the scan compared with
# the reference scan. Further away there is too little overlap, and a
# mismatch would be worse than no correction at all.
MATCH_RADIUS_M = 4.0

# Mean residual distance after matching up to which the result is accepted.
# Above that, the match counts as failed.
MATCH_MAX_RESIDUAL_M = 0.18

# How strongly a correction is applied per pass (0..1). Low, so that a
# single mismatch does not throw off the position.
MATCH_TRUST = 0.55

# Matching rate. More often brings little -- the lidar only spins about five
# times per second.
MATCH_HZ = 4.0

# --- Mapping (SLAM in the ROS container) ----------------------------------------

# The map is built by slam_toolbox in ROS2 Foxy in the Docker container. But
# our server holds the lidar and the board; it feeds scans and pose into the
# container (mapping/scan_feed.py, rationale: E8). The environment variables
# ROSMAP_* from mapping/manager.py override the first values.
MAP_CONTAINER = "x3"
MAP_ROS_SETUP = "/opt/ros/foxy/setup.bash"
MAP_SCAN_TOPIC = "/scan"

# How often (Hz) the pose is sent to ROS. slam_toolbox needs the pose at
# exactly the time of each scan; so it must be denser than the lidar
# revolution (5.5 Hz).
MAP_FEED_HZ = 20.0

# Angular grid of the fed scan: this many beams per revolution.
# slam_toolbox fixes the beam count at the first scan and discards every
# later one with a different count. But the A1 delivers a slightly different
# number of points every time -- hence the fixed grid.
MAP_SCAN_BEAMS = 360

# If the wheel pose jumps further than this between two lidar revolutions,
# it was not driving but a reset of the starting point. SLAM does not get to
# see the jump -- it would take it for real motion and tear the map apart.
MAP_JUMP_M = 0.3

# Lidar odometry (navigation/scan_odometry.py): the heading comes from
# matching consecutive scans, because the IMU on the X3 does not provide a
# heading angle. Up to this mean residual distance a match counts as
# successful; two scans taken shortly after each other usually match to
# 2-4 cm.
MAP_ICP_MAX_RESIDUAL_M = 0.08
# After this much motion the reference scan is renewed. Larger: less drift,
# but the scans overlap less well.
MAP_REF_M = 0.25
MAP_REF_DEG = 10.0
# longer than this (s) between two scans means the lidar was gone (usb
# dropout): the next scan is flagged, never written into a map
SCAN_ODO_GAP_S = 1.0
# wheel travel across such a gap larger than this (m) was a start point reset
SCAN_ODO_GAP_MAX_M = 2.0

# --- Mapping drive (navigation/mapping_drive.py) ---
#
# When mapping it drives like a robot vacuum: once around with the wall on
# the right, then lanes parallel to the wall. Leisurely, so that SLAM knows
# every spot from several scans.

# Speed on lanes and along the wall (m/s), sideways when shifting, turning.
MAPPING_DRIVE_SPEED = 0.15
MAPPING_DRIVE_SIDE_SPEED = 0.12
MAPPING_DRIVE_TURN_SPEED = 0.5  # rad/s; below this the motors do not start reliably

# Distance from the lidar center to the wall during the wall-following lap.
# Half the robot width (0.12 m) plus room for steering errors.
MAPPING_DRIVE_WALL_DISTANCE_M = 0.40

# Spacing of the lanes. The lidar sees many meters, so for the map the lanes
# do not need to be as dense as when vacuuming -- only dense enough that it
# looks behind furniture.
MAPPING_DRIVE_LANE_SPACING_M = 0.8

# Half the robot length plus margin: this much room must be free to the side
# when it slides over to the next lane.
MAPPING_DRIVE_HALF_LENGTH_M = 0.22

# Wall-following lap is done when it is this close to the start again, after
# having driven at least MAPPING_DRIVE_LAP_MIN_M ...
MAPPING_DRIVE_LAP_M = 0.6
MAPPING_DRIVE_LAP_MIN_M = 3.0
# If the lap is shorter, it was not a wall but an obstacle in the middle of
# the room (pillar, sofa, table): it leaves it and looks for the wall. A
# 2 x 2 m room already has an 8 m perimeter, a good 5 m when driven along the
# wall.
MAPPING_DRIVE_ISLAND_M = 5.0
# ... but at the latest after this many seconds (open doors, angled rooms:
# then it might never come back).
MAPPING_DRIVE_WALL_FOLLOW_MAX_S = 300.0

# Maximum duration of the whole mapping drive (s), after which it stops.
# With continuing into other rooms (FRONTIER_*) an apartment takes longer
# than a single room.
MAPPING_DRIVE_MAX_S = 3600.0

# Once the first room is covered (or it cannot get any further there), it
# does not stop but heads for the next spot where the map turns into the
# unknown -- open doors, hallways, shadows behind furniture. Only when no
# such spot is reachable anymore is the map finished.
FRONTIER_ACTIVE = True
# Smaller transitions into the unknown (m) are measurement gaps, not
# passages.
FRONTIER_MIN_M = 0.4
# A new frontier this close (m) to a spot already visited is no longer a
# candidate: what is still unknown after driving there cannot be seen from
# there (mirror, glass, too far away).
FRONTIER_DONE_M = 0.8
# Arriving at the frontier: getting this close (m) is enough, the lidar sees
# far into it from there.
FRONTIER_NEAR_M = 0.5
# This many frontiers in a row may be missed (blocked, no path) before the
# mapping drive ends.
FRONTIER_MAX_ERRORS = 6
# At the end, drive back to the map's starting point -- it is then
# positioned correctly for the next drive with this map.
MAPPING_DRIVE_RETURN = True

# Wait longer for the lidar when mapping than when driving randomly (s): on
# the X3 the A1 disconnects and reconnects during voltage dips, and a long
# mapping drive should not end because of that.
MAPPING_DRIVE_LIDAR_WAIT_S = 30.0
# If the drive fails during the mapping drive (USB reset), it stops and
# continues after reconnecting, provided that happens within this many
# seconds. SLAM and the map keep running in the meantime.
MAPPING_DRIVE_RESUME_S = 60.0
# If all pages (/map and app) close, it waits this long (s) before
# stopping: a phone whose screen briefly turns off should not end the drive.
# After that the rule applies again: without a watcher it does not drive.
MAP_WATCHER_WAIT_S = 20.0

# --- Using the map: localization, planning, driving to a goal -------------------
#
# Once a map exists (live while mapping, saved afterwards), the robot knows
# where it is in it and, on request, drives to a point on the map
# (rationale: E12 in docs/decisions.md).

# How often (Hz) the lidar scan is matched against the map.
NAV_LOCALIZATION_HZ = 4.0
# Up to this distance (m) a map point counts as hit. The map's distance
# field ends at NAV_DISTANCE_MAX_M.
NAV_HIT_M = 0.15
NAV_DISTANCE_MAX_M = 1.0
# corridor check: scan points this close (m) count as the same wall piece
NAV_NORMAL_REACH_M = 0.3
# Minimum share of points hit for a match to count. Furniture that was moved
# and people hit nothing -- hence not 100 %.
NAV_MIN_SHARE = 0.45
# A match may not shift the pose by more than this (m, degrees), otherwise
# it has probably found a wrong, similar spot.
NAV_MAX_JUMP_M = 0.4
NAV_MAX_JUMP_DEG = 20.0
# Weight of a successful match (0..1). Smaller: calmer, but follows more
# slowly.
NAV_TRUST = 0.5
# After this long (s) without a successful match the pose counts as
# uncertain. Drives to a goal then stop.
NAV_CONFIDENT_S = 4.0
# Searching for its own pose (after loading a map, after being lifted):
# this far (m) around the hint, on this grid.
NAV_SEARCH_RADIUS_M = 1.5
NAV_SEARCH_GRID_M = 0.1
NAV_SEARCH_DEG = 5.0
# Minimum share of points hit for a search to count: when it searches on its
# own (after loading, after being lifted), it must be a clear hit --
# rectangular rooms look alike, a wrong pose would be worse than none. If
# someone has shown on the map where it is, less is enough.
NAV_SEARCH_MIN_SHARE = 0.8
NAV_HINT_MIN_SHARE = 0.6
# If a clearly different pose (further than this many m or degrees) fits
# almost as well (within this share), the search is ambiguous: better ask
# back then.
NAV_AMBIGUOUS_M = 0.5
NAV_AMBIGUOUS_DEG = 30.0
NAV_AMBIGUOUS_SHARE = 0.05

# Path planning: on a coarser grid (m) than the map; that is enough for
# paths and computes on the Pi in fractions of a second.
NAV_PLAN_RESOLUTION_M = 0.1
# No path passes a wall closer than this (m, from the lidar center): half
# the robot diagonal (0.21 m) plus margin. A passage therefore needs 0.5 m.
NAV_SAFETY_M = 0.25
# Up to this distance (m) being close to a wall costs extra -- so paths run
# through the middle of a door and not along its edge. at most 1 + this times
# the normal price per cell; 3 made doorways and spots among chair legs so dear
# that the planner drove around (checked 24.11. on first_big_map: up to 40 %
# longer routes); at 1.5 they take the short way and keep >= 0.32 m in 90 %
NAV_PREFERRED_DISTANCE_M = 0.5
NAV_WALL_COST = 1.5
# cluttered spots (between chair rows and table legs, clearance below this
# distance in m) cost up to NAV_OPEN_COST more per cell, so routes keep to the
# open aisles and only turn into a row where the goal is. the map knows thin
# legs only partly: a row that looks passable stopped the robot, the replan
# went into the next row (robot log 10.12.). 0 switches it off
NAV_OPEN_DISTANCE_M = 0.8
NAV_OPEN_COST = 1.0
# furniture from the 3d map (depth camera): the lidar at ~20 cm sees tables and
# chairs only as a few leg dots, so the 2d map shows open floor across the
# seating rows and the planner drew straight lines through them (robot log
# 10.12.: the guard stopped, the replan went into the next row). the shown 3d
# blocks between these heights (m above the floor, like the depth guard) count
# as clearance like walls. False: plans from the 2d map alone
NAV_USE_FURNITURE = True
NAV_FURNITURE_MIN_Z_M = 0.08
NAV_FURNITURE_MAX_Z_M = 0.40
# a plan cell (NAV_PLAN_RESOLUTION_M) counts as furniture from this many blocks
# on: a chair leg gives 10 or more, a stray depth pixel one or two (map 3.75: 2848
# cells with any block, 2351 with 4 or more)
NAV_FURNITURE_MIN_BLOCKS = 4
# furniture is a soft obstacle: closer than NAV_SAFETY_M it costs half to all
# of this per cell on top, instead of being a wall. routes keep to the aisles
# and still reach a person lying between the rows; a moved chair or someone who
# stood there while recording cannot close a door. 6 prefers a detour up to
# about eight times the stretch through the row
NAV_FURNITURE_COST = 6.0
# the furniture is recomputed from the 3d map at most this often (s) while it
# is growing (one pass over all blocks, ~0.2 s on the pi)
NAV_FURNITURE_REFRESH_S = 10.0
# random routes (healthbot search drives, HEALTH_RANDOM_ROUTE): a smooth random surcharge of
# up to this times the cell price, so a* picks a different reasonable route per
# drive instead of always the same shortest one. 1.0 allows at most twice the
# length in theory, in practice it only swaps between similar routes (other
# door, other side of a table); 0 switches it off
ROUTE_VARIETY = 1.0
# size (m) of the random blobs: smaller only wiggles the path, larger than
# the room gives one surcharge for everything and no choice
ROUTE_VARIETY_SCALE_M = 1.0
# If the goal lies in a wall or too close to one, it is moved up to this far
# (m) to the nearest drivable spot.
NAV_GOAL_SNAP_M = 0.6
# a tapped goal needs known free space within this distance (m): what was
# never scanned could be a wall
NAV_GOAL_KNOWN_M = 0.3

# Driving along the path.
NAV_DRIVE_SPEED = 0.25
NAV_TURN_MAX = 0.6  # rad/s, for aligning with the direction of travel
# Waypoint reached when it is this close (m); goal reached at
# NAV_GOAL_TOLERANCE_M.
NAV_WAYPOINT_M = 0.3
NAV_GOAL_TOLERANCE_M = 0.15
NAV_GOAL_DEG = 8.0
# Strayed further than this (m) from the path: replan.
NAV_DEVIATION_M = 0.7
# If the path is blocked for this long (s), it replans around it; the
# blocked spot counts as a wall for NAV_BLOCK_S.
NAV_BLOCKED_S = 3.0
NAV_BLOCK_S = 60.0
NAV_BLOCK_RADIUS_M = 0.3
# Replan this many times in a row, then give up.
NAV_MAX_REPLANS = 5
# drives to a goal and home (also the healthbot's) use the depth camera, so
# what lies below the lidar plane (low boxes, chair legs) goes into avoidance
# and the drive guard; robot test 01.12.: it drove into a low object the
# lidar did not see, the camera only ran while exploring
NAV_USE_DEPTH = True
# stuck on such a drive: the progress watch (PROGRESS_*) has to say "no
# progress" this many times in a row (about NAV_STUCK_VERDICTS x
# PROGRESS_WINDOW_S seconds), a single verdict may be a bump ...
NAV_STUCK_VERDICTS = 2
# ... and verdicts further apart than this (s) do not add up
NAV_STUCK_RESET_S = 5.0
# then it remembers the spot as a phantom (PROGRESS_PHANTOM_S), backs off this
# long (s) at this speed (m/s), about 30 cm so the detour can pass the spot
# diagonally, and tries another way: by map it plans around the spot, without
# one the detour picks another direction; at most this many tries per drive
NAV_UNSTICK_S = 2.5
NAV_UNSTICK_SPEED = 0.12
NAV_STUCK_MAX_TRIES = 6
# backing off goes away from the spot, turned this far (degrees) to one side,
# first that fits wins; sides alternate from try to try so the next attempt
# passes beside the spot instead of in front of it again
NAV_UNSTICK_SIDE_DEG = (45.0, 60.0, 30.0, 75.0)
# look-ahead while driving to a goal: every NAV_SCAN_CHECK_S the fresh scan
# is checked for something on the next NAV_SCAN_CHECK_M of the route (within
# half the robot width plus the margin) that the map does not know, e.g. a
# closed door. seen at the same spot on two checks in a row (a person
# walking by is gone by then) it counts as blocked for NAV_BLOCK_S and the
# route is planned around it right away
NAV_SCAN_CHECK_S = 1.0
NAV_SCAN_CHECK_M = 2.5
NAV_SCAN_CHECK_MARGIN_M = 0.05
NAV_SCAN_CHECK_MIN_POINTS = 3
# Maximum duration of a drive to a goal: this many seconds per meter of
# path, but at least NAV_DRIVE_MIN_S.
NAV_DRIVE_S_PER_M = 12.0
NAV_DRIVE_MIN_S = 60.0

# Stored trail in the display: one point per this many meters, at most this
# many points.
NAV_TRAIL_M = 0.1
NAV_TRAIL_MAX = 3000

# Mapping in the simulation (--mock): no Docker, no slam_toolbox. The map is
# then built in Python from the simulated lidar, so that the /map page and
# everything that uses the map works at the desk.
MAP_SIM_RESOLUTION_M = 0.05
MAP_SIM_HZ = 2.0
# Imaginary apartment instead of a single room: a partition wall with a
# door. For continuing into the neighboring room (--mock, tests). Switch on
# without changing the file: ROSMASTER_MOCK_WOHNUNG=1 python main.py --mock
MOCK_APARTMENT = os.environ.get("ROSMASTER_MOCK_WOHNUNG") == "1"

# If no map arrives this long (s) after starting, the page reports it along
# with the SLAM log. slam_toolbox publishes the map every 5 s; so the first
# one should be there after a few seconds.
MAP_FIRST_MAP_S = 20.0

# The page shows this many last lines of the SLAM log.
MAP_LOG_LINES = 15

# --- Always-on mapping (mapping/live_mapper.py, E14) ----------------------------
#
# the map grows on every drive, but only behind scans the localization is
# sure about (navigation/integrate_gate.py); one persistent main map

# off: no map is built or changed while driving (a loaded map still works)
LIVE_MAP_ENABLED = True
# lidar odometry runs permanently, not only while a map is loaded
LIVE_LOCALIZATION_ALWAYS = True
# name of the main map in the map folder
LIVE_MAP_NAME = "hauptkarte"
LIVE_MAP_RESOLUTION_M = 0.05
# grid grows in steps of this many metres, never beyond the maximum size
LIVE_MAP_GROW_M = 4.0
LIVE_MAP_MAX_SIZE_M = 60.0

# log-odds per hit / per free pass and their limits
LIVE_MAP_HIT_LO = 0.85
LIVE_MAP_MISS_LO = -0.35
LIVE_MAP_LO_MIN = -2.5
LIVE_MAP_LO_MAX = 3.5
# from here a cell counts as wall / as free for localization and planning;
# one hit (0.85) stays below the wall threshold, so a passing person or a
# single bad scan never becomes a wall
LIVE_MAP_OCC_LO = 1.6
LIVE_MAP_FREE_LO = -1.0
# walls only up to this range: 1° heading error is 10 cm at 6 m
LIVE_MAP_HIT_RANGE_M = 6.0
# free space only along the first metres of each ray, ending before the hit
LIVE_MAP_FREE_RANGE_M = 4.0
LIVE_MAP_FREE_MARGIN_M = 0.10
# cells this sure at session start are established: changes count less and
# are capped per session, so one bad session can weaken a wall to unknown but
# never punch a free hole into it
LIVE_MAP_ESTABLISHED_LO = 2.5
LIVE_MAP_ESTABLISHED_WEIGHT = 0.3
LIVE_MAP_SESSION_CHANGE_MAX = 2.0
# cells under the robot (within this radius of the lidar, m) become free on
# every scan written: where it stands there is no wall. half the robot width,
# so only cells the body surely covers; 0 = off
LIVE_MAP_FOOTPRINT_CLEAR_M = 0.125  # = ROBOT_HALF_WIDTH_M, defined further down
# ... to this log-odds value, clearly free
LIVE_MAP_FOOTPRINT_LO = -1.5
# a scan is only a candidate after this much motion since the last one written
# (a robot standing in front of a person writes the person at most once)
LIVE_MAP_MIN_MOVE_M = 0.10
LIVE_MAP_MIN_MOVE_DEG = 5.0
# seed values when importing a trinary map (pgm, slam_toolbox)
LIVE_MAP_SEED_OCC_LO = 3.0
LIVE_MAP_SEED_FREE_LO = -2.0
# empty map: this many good scans at standstill found it
LIVE_BOOTSTRAP_SCANS = 3
# ... moving more than this between them starts the founding again (m, deg)
LIVE_BOOTSTRAP_MAX_MOVE_M = 0.02
LIVE_BOOTSTRAP_MAX_TURN_DEG = 1.0
# free-space rays per scan that are written (hits always all); more cost time and add little
LIVE_MAP_MAX_RAYS = 240

# new snapshot for localization and planner at most this often (s)
LIVE_MAP_SNAPSHOT_S = 2.0
# save when changed at most this often (s), keep this many backups
LIVE_MAP_SAVE_S = 60.0
LIVE_MAP_BACKUPS = 3
# remember the last confident pose for the next start at most this often (s)
LIVE_POSE_SAVE_S = 10.0
# ... and only after this much motion since the saved one (m, deg)
LIVE_POSE_SAVE_MOVE_M = 0.05
LIVE_POSE_SAVE_MOVE_DEG = 5.0
# after a start the pose is searched here first: radius around the last pose (m)
LIVE_START_SEARCH_NEAR_M = 0.5

# --- integrate gate (navigation/integrate_gate.py) ---
# hard = freeze the map at once and confirm again; soft = skip this scan
# share of known points that hit a wall (below the hard value: hard)
LIVE_GATE_MIN_SHARE = 0.70
LIVE_GATE_HARD_SHARE = 0.50
# mean distance of the hits to the wall (m); a wall one cell thin already
# gives half a cell to a cell (2.5-5 cm) without any lidar noise
LIVE_GATE_MAX_RESIDUAL_M = 0.08
# overlap with established map: absolute points and share of the scan
LIVE_GATE_MIN_KNOWN = 70
LIVE_GATE_MIN_KNOWN_SHARE = 0.35
# corridor check: weakest direction of the match (0 = unconstrained, 0.5 = ideal)
LIVE_GATE_MIN_CONSTRAINT = 0.10
LIVE_GATE_DEGENERATE_S = 3.0
# raw match vs prediction (twice this: hard)
LIVE_GATE_MAX_JUMP_M = 0.08
LIVE_GATE_MAX_JUMP_DEG = 3.0
# spread of the correction over the last accepted matches; beyond it the
# scan is skipped, beyond LIVE_GATE_WINDOW_HARD times it the map freezes (on
# the robot 5-10 cm happen while driving, a wrong match is much further off)
LIVE_GATE_WINDOW_N = 8
LIVE_GATE_WINDOW_M = 0.08
LIVE_GATE_WINDOW_DEG = 3.0
LIVE_GATE_WINDOW_HARD = 2.0
# ... plus this much per metre driven inside the window (odometry drift)
LIVE_GATE_DRIFT_M_PER_M = 0.10
LIVE_GATE_DRIFT_DEG_PER_M = 4.0
# ... and per radian turned (it drifts most while turning on the spot)
LIVE_GATE_DRIFT_DEG_PER_RAD = 4.0
# after the lidar was gone (usb dropout) nothing is written for this long (s)
LIVE_GATE_RECONNECT_HOLD_S = 5.0
# a1 scans are distorted while turning (0.18 s per revolution: at 0.15 rad/s
# the robot turns 1.5° within one scan); faster turns are only skipped
LIVE_GATE_MAX_OMEGA = 0.15
LIVE_GATE_MAX_SPEED = 0.35
# carried: the lidar odometry moves faster than this (m/s) and the wheels
# less than this share of it
LIVE_GATE_CARRY_MIN_SPEED = 0.08
LIVE_GATE_CARRY_WHEEL_SHARE = 0.25
# both speeds over this window (s): from one scan to the next the a1's
# matching jitter of 1-2 cm already looks like 0.1 m/s at standstill
LIVE_GATE_CARRY_WINDOW_S = 0.4
# lidar odometry healthy: this many good icp matches in a row
LIVE_GATE_ODO_GOOD_N = 3
LIVE_GATE_MAX_AGE_S = 0.4
# soft failures longer than this freeze as well
LIVE_GATE_SOFT_MAX_S = 3.0
# back from frozen: this many strict matches over at least this long (more
# made the map stand still most of the time on the robot)
LIVE_GATE_CONFIRM_N = 5
LIVE_GATE_CONFIRM_SHARE = 0.75
LIVE_GATE_CONFIRM_MIN_S = 1.5
# a scan is written only after this many later scans also passed
LIVE_GATE_LAG_N = 2

# --- localization when unsure ---
# confident only while the lidar odometry drove at most this far since the
# last good match (m)
NAV_BLIND_MAX_M = 0.5
# after a successful search this many good matches before it counts as sure
NAV_CONFIRM_AFTER_SEARCH = 2
# lost: local search radius grows with the distance driven blind
NAV_LOST_RADIUS_BASE_M = 0.5
NAV_LOST_RADIUS_PER_M = 0.5
# search near the breadcrumbs first (m)
NAV_CRUMB_SEARCH_M = 0.8
# after this many failed local stages the radius doubles up to
# NAV_LOST_MAX_RADIUS_M around the prediction; the whole map only with
# NAV_LOST_GLOBAL: a similar room elsewhere fits as well, and a pose 5 m off
# is worse than none (robot test 07.12.: a 26 cm jump ended at x=9.5 by a global search)
NAV_LOST_GLOBAL_AFTER = 3
NAV_LOST_MAX_RADIUS_M = 3.0
NAV_LOST_RADIUS_GROW = 2.0
NAV_LOST_GLOBAL = False
NAV_GLOBAL_SEARCH_S = 10.0
# share of hits for a search around the prediction: the prior narrows it
# down already, 0.8 failed with a person standing next to the robot
NAV_LOST_MIN_SHARE = 0.7

# --- way back (navigation/breadcrumbs.py) ---
BREADCRUMB_M = 0.2
BREADCRUMB_MAX = 5000
BREADCRUMB_SIMPLIFY_M = 0.08
# cells this close to the driven trail are preferred and stay drivable with a
# little less wall clearance -- the robot was physically there
BREADCRUMB_CORRIDOR_M = 0.15
BREADCRUMB_COST_FACTOR = 0.5
BREADCRUMB_MIN_CLEARANCE_M = 0.20
# a guessed path may follow the trail itself (this close to the crumbs, m)
# even where the map has a wall: the robot drove there, so it was a door
# leaf, a person or noise -- the lidar checks on site
BREADCRUMB_CORE_M = 0.1
# neighbouring strict crumbs further apart than this are not joined in the
# corridor: something in between was not driven strictly
BREADCRUMB_FILL_GAP_M = 0.5
# crumbs sent to the /map page and kept in the saved map
BREADCRUMB_DISPLAY_MAX = 600
BREADCRUMB_SAVE_MAX = 2000
# no sure path to the goal: plan the likely one through the unknown and
# narrow spots, drive it and look on site (replanning every NAV_GUESS_REPLAN_S
# while the map grows there); unknown cells cost this many times as much
NAV_GUESS_PATHS = True
NAV_GUESS_UNKNOWN_COST = 4.0
NAV_GUESS_CLEARANCE_M = 0.20
NAV_GUESS_REPLAN_S = 2.0
# map drives that lose the pose stop, relocalize and continue
NAV_RELOCALIZE_WAIT_S = 20.0
# a jump in the lidar picture during a map drive (lifted?) first stops it and
# searches the pose again, at most this many times per drive; a robot really
# lifted does not find its pose and ends after NAV_RELOCALIZE_WAIT_S (robot
# test: fast driving and turning ended map drives after a few seconds)
NAV_LIFT_PAUSES = 3
# a lift alarm while the map tracking is sure is ignored (wheel slip on a
# turn), but not a second one within this time (s): then it is lifted
NAV_LIFT_TRUST_MAP_S = 5.0
NAV_RELOCALIZE_TURN = True
NAV_RELOCALIZE_TURN_AFTER_S = 5.0
NAV_RELOCALIZE_OMEGA = 0.3
# the search turn: this far left, twice as far right, back to the middle (degrees)
NAV_RELOCALIZE_TURN_DEG = 30.0
NAV_RESUME_CONFIRM_N = 3

# --- Collision avoidance during manual control ----------------------------------

# Off by default: whoever steers by hand usually sees the robot and does not
# want to be patronized. Can be switched on in the app.
COLLISION_ENABLED = False

# Minimum distance in the direction of travel, measured from the lidar
# center as before. Adjustable with a slider in the app. Checked via the
# drive guard (below): the robot's edge keeps (distance - ROBOT_FRONT_M)
# clearance all around, i.e. exactly this distance from the lidar center at
# the front.
COLLISION_DISTANCE_M = 0.35

# Slider limits. Below 15 cm the lidar sees nothing reliable anymore; above
# 1.5 m something would almost always be in the way in a room.
COLLISION_MIN_M = 0.15
COLLISION_MAX_M = 1.5

# --- Drive guard: collision check using the footprint (safety/drive_guard.py) ---
#
# Applies to everything that drives by itself (quelle="autonom": explorer,
# mapping drive, homing, interaction, precise drive commands), and to manual
# control when the obstacle stop is on there. For every command it predicts
# where the footprint will go -- also on arcs and when turning; if a lidar
# point lies inside, it brakes in time.

# Footprint, measured from the lidar center. The X3 protrudes ~0.15 m at
# the front, the width is 0.245 m. The rear is estimated -- measure it on
# the robot. This is the only place for it: arc planning (AVOID_*) uses the
# same values, otherwise the drive guard would brake arcs the planner
# considers safe.
ROBOT_FRONT_M = 0.15
ROBOT_REAR_M = 0.17
ROBOT_HALF_WIDTH_M = 0.125

# Minimum clearance the robot's edge keeps when driving autonomously.
# Must be smaller than AVOID_MARGIN_M (planner): the safety layer is the
# inner limit. With equal values, every bit of noise in the scan would choke
# planned arcs. was 0.04: latency, slip when braking and a leg missing from
# a scan ate those 4 cm and it touched table and chair legs (09.12.)
GUARD_MARGIN_M = 0.08

# lidar points of the last this many seconds stay in the guard, moved along
# with the commands it let through: a thin leg gives the a1 one point or none
# per turn. about three scans; a person walking by leaves a short trail
GUARD_MEMORY_S = 0.4
# no check for this long (s): the robot may have moved without the guard
# (manual driving), the remembered points are dropped
GUARD_MEMORY_GAP_S = 0.3

# On the X3 ~0.22 s pass from command to effect (sensor check 28.10.); plus
# the age of the scan. During that time it keeps driving without braking.
GUARD_REACTION_S = 0.25

# Deceleration assumed for braking. Deliberately below the braking ramp
# (RAMP_BRAKE_XY): mecanum wheels slip when braking.
GUARD_BRAKE = 1.0       # m/s²
GUARD_BRAKE_TURN = 3.0  # rad/s²

# The scan must not be older than this, otherwise it stands still (it does
# not drive blind).
GUARD_SCAN_MAX_S = 0.5

# Below this share of the speed it stops completely: the motors no longer
# translate such slow speeds into motion on the floor.
GUARD_MIN_SHARE = 0.2

# If an autonomous drive cannot proceed for this long (s) because of the
# drive guard, it gives up instead of standing in front of the obstacle
# forever.
GUARD_STUCK_S = 10.0

# The obstacles from the depth camera (including the memory, below) feed
# into the drive guard -- it then also brakes for chair legs and cable
# ducts that lie below the lidar plane.
GUARD_WITH_DEPTH = True

# --- Depth camera (Orbbec Astra, sensors/depth.py) -------------------------------
#
# The lidar only sees in its own plane (~17 cm above the floor). Below that
# -- chair legs, skids, cable ducts, bed frames -- it runs into things and
# gets stuck. The depth camera sees everything ahead between the floor and
# the top of the robot. Accessed via Orbbec's OpenNI2 build (located in the
# Yahboom container, see scripts/setup_orbbec.sh), without ROS.

DEPTH_ACTIVE = True
# Folder containing libOpenNI2.so and OpenNI2/Drivers/liborbbec.so.
DEPTH_OPENNI_PATH = "~/orbbec_openni2"
# 320x240 is enough for obstacles and saves computing time and USB bandwidth.
DEPTH_WIDTH = 320
DEPTH_HEIGHT_PX = 240
# How often (Hz) a frame is evaluated; the camera delivers 30.
DEPTH_HZ = 8.0
# Mounting, measured from the lidar center on the floor: height of the
# camera above the floor, forward offset, downward tilt. Measure on the
# robot -- the floor detection compensates for rough errors as long as it
# sees the floor.
# measured 24.11.2026: 14 cm high, set level (was ~10 deg down before). the
# dark floor in the lab returns no depth, so these values are what counts
DEPTH_CAMERA_HEIGHT_M = 0.14
DEPTH_CAMERA_FORWARD_M = 0.05
DEPTH_CAMERA_TILT_DEG = 0.0
# Only this range in front of the robot is evaluated (m). Below ~0.6 m the
# Astra Pro does not measure at all (minimum range), further away it becomes
# inaccurate, and there the lidar sees things anyway before they matter.
DEPTH_MIN_M = 0.55
DEPTH_MAX_M = 1.8
# Anything this high above the detected floor counts as an obstacle (m). Not
# below ~4 cm at the bottom, otherwise every carpet edge and the noise of the
# floor becomes an obstacle; at the top up to just above the top of the
# robot.
DEPTH_MIN_HEIGHT_M = 0.04
DEPTH_MAX_HEIGHT_M = 0.40
# If the camera sees no floor (dark, shiny), only the mounting values count.
# Then be more cautious: start higher and do not look as far -- 2° of wrong
# tilt is already 6 cm at 1.8 m.
DEPTH_NO_FLOOR_MARGIN_M = 0.05
DEPTH_NO_FLOOR_MAX_M = 1.3
# Grid cell (m) and minimum number of points per cell: single outliers in
# the depth image should not create an obstacle, a chair leg has dozens.
DEPTH_CELL_M = 0.05
DEPTH_MIN_POINTS_PER_CELL = 4
# A depth frame must not be older than this, otherwise the camera counts as
# off.
DEPTH_MAX_AGE_S = 1.0
# Wait time (s) before the next connection attempt after an error.
DEPTH_RETRY_S = 5.0

# Memory (navigation/obstacle_memory.py): below 0.6 m the camera is blind
# -- exactly where the obstacle matters. What it saw further ahead is
# therefore carried along with the robot's own motion until it has passed.
# A point stays for at most this long (s), and only up to this distance.
DEPTH_MEMORY_S = 30.0
DEPTH_MEMORY_M = 2.5

# Display (/tiefe/stream): color scale from near (red) to far (blue), in m.
DEPTH_VIEW_NEAR_M = 0.5
DEPTH_VIEW_FAR_M = 3.0
# Overlaid on this color image (same Orbbec, the camera next to it).
DEPTH_OVERLAY_CAMERA = "orientierung"
# The two cameras sit ~2.5 cm apart and have different fields of view. The
# scaling comes from the fields of view; whatever is still off, shift it by
# hand here (pixels in the color image, + = right/down) and zoom (1.0 =
# field of view only).
DEPTH_OVERLAY_SHIFT_PX = (0, 0)
DEPTH_OVERLAY_ZOOM = 1.0
# Opacity of the depth colors over the color image (0..1).
DEPTH_OVERLAY_OPACITY = 0.45

# --- Progress watch (navigation/progress.py) ------------------------------------
#
# Compares what was driven (command after ramp and drive guard) with the
# motion the lidar sees (ICP of two scans). If it turns its wheels but does
# not get anywhere, it is stuck on something nobody can see.
PROGRESS_ACTIVE = True
# Comparison window (s) and how often (s) a scan is remembered.
PROGRESS_WINDOW_S = 2.0
PROGRESS_TICK_S = 0.5
# Only judged from this much commanded motion within the window onwards.
PROGRESS_MIN_DIST_M = 0.12
PROGRESS_MIN_TURN_DEG = 25.0
# Stuck if, according to the lidar, less than this share of it happened.
PROGRESS_SHARE = 0.3
# An imaginary obstacle is placed where it got stuck, so that it does not
# drive right back into it. It stays for this long (s).
PROGRESS_PHANTOM_S = 30.0
# The imaginary obstacle reaches this far (m) beyond the robot's width on
# each side: what it pushed against is often wider than the robot, and with
# only the robot's width the next try hits the same thing a little further over
PROGRESS_PHANTOM_SIDE_M = 0.10
# After this long without a new recovery, the attempts are counted afresh
# when mapping (when driving randomly, EXPLORE_FREE_RESET_S takes care of
# this).
PROGRESS_RECOVERED_S = 15.0

# --- Homing ------------------------------------------------------------------------

# Rate at which the pose is updated. Higher = more accurate, but the
# inaccuracy comes from wheel slip anyway, not from this rate.
ODOMETRY_HZ = 20

# Take the heading from the board's IMU attitude? Off: the sensor check of
# 28.10. shows that get_imu_attitude_data() permanently returns 0 on the X3.
# That froze the angle (theta stayed at 0, only lidar matching moved it),
# and homing, exploring and localization computed with the wrong direction.
# Instead, the turn rate measured by the board is integrated.
# Only switch on if the IMU demonstrably reports a real angle -- even then
# it is discarded as soon as it stands still while turning.
ODOM_IMU_HEADING = False

# Above this turn rate (rad/s) an IMU angle must change visibly; if it does
# not do so over ODOM_IMU_CHECK_S, the IMU counts as unusable.
ODOM_IMU_CHECK_OMEGA = 0.3
ODOM_IMU_CHECK_S = 1.0

# Speed of automatic homing. Deliberately leisurely: the pose comes from
# dead reckoning, and detouring (DETOUR_*) needs time to look.
HOME_SPEED = 0.25        # m/s

# Within this distance of the starting point the drive counts as finished.
# Going smaller is not worth it -- dead reckoning is less accurate than that.
HOME_TOLERANCE_M = 0.12

# Slow down over the last centimeters, otherwise it overshoots the goal.
HOME_SLOWDOWN_M = 0.4

# Emergency brake: homing aborts after this time. Prevents the robot from
# driving around endlessly with a drifted pose.
HOME_TIMEOUT_S = 60.0

# Distance that must stay free in the direction of travel. If it is not, it
# slides past diagonally (DETOUR_*); only if there is no room anywhere for
# HOME_DETOUR_WAIT_S does it stop and report it.
HOME_STOP_DISTANCE_M = 0.45

# Half the opening angle of the monitored area, in degrees. Too narrow
# misses table legs beside the driving line, too wide stops for walls that
# could easily be passed.
HOME_CONE_DEG = 35.0

# --- Precise drive commands ("2 Meter vor", "90 Grad drehen") ---------------------
# See navigation/maneuver.py. Measured with the lidar: each scan is matched
# against one from the start, which shows how far it has really driven or
# turned. Wheels and IMU only provide the estimate between two scans (the
# IMU rotation is unreliable on the X3).

MANEUVER_SPEED = 0.20         # m/s  at most, when driving
MANEUVER_MIN_SPEED = 0.05     # m/s  below this the motors do not start reliably
MANEUVER_KP_V = 1.2           # (m/s)/m  speed per meter of remaining distance
MANEUVER_TURN = 0.6           # rad/s at most, when turning
# Below 0.4 rad/s the motors do not start reliably on the floor (explorer).
MANEUVER_MIN_TURN = 0.4
MANEUVER_KP_W = 1.5           # (rad/s)/rad
# For this long (s) after starting to turn from standstill, the commanded
# rotation does not count yet. Otherwise the estimate considered small
# corrections (1-2°) done after a single tick -- the ramp was only putting
# out 0.3 rad/s at that point, the motors did not start, and the lidar
# measured the same remainder again while standing (floor test 03.11.: three
# times in vain, then "fast erledigt").
MANEUVER_STARTUP_S = 0.25
# Done when remaining distance and remaining angle are below these ...
MANEUVER_TOLERANCE_M = 0.03
MANEUVER_TOLERANCE_DEG = 2.0
# ... and a lidar scan taken while standing confirms it as well: while
# driving, one revolution of the A1 (0.18 s) is distorted. At most this many
# corrections.
MANEUVER_MAX_CORRECTIONS = 3
MANEUVER_SETTLE_S = 0.3         # after stopping wait this long, then measure
# Match as much as possible against the scan from the start: the lidar sees
# all around, so after a turn it sees the same walls. Every change of the
# reference scan brings some error (in the simulation ~0.2° per change; with
# a change every 25° it was off by 3.4° after 360°).
# The reference is only changed when matching gets worse -- it drives out of
# the room, the old walls disappear: mean residual distance larger than ...
MANEUVER_NEW_REF_RESIDUAL_M = 0.06
# ... or less than this share of the points finds a partner.
MANEUVER_NEW_REF_PAIRS = 0.6
# While driving, get within this fraction of the tolerance -- otherwise it
# stopped just inside (2.9 of 3 cm), and any inaccuracy tipped it outside.
# Not much smaller: with one third (1 cm) the goal was within the
# measurement accuracy, and it corrected three times in vain.
MANEUVER_GOAL_SHARE = 0.5
# Matching may fail continuously for this long (s), then it stops
# (unfamiliar surroundings, lidar gone) -- driving blind would be inaccurate
# and unsafe.
MANEUVER_BLIND_S = 2.0
# Limits for one command.
MANEUVER_MAX_M = 5.0
MANEUVER_MAX_DEG = 720.0
# Only turn if there is this much room all around (corners swing out), m
# from the lidar center. Only a fallback without the drive guard now;
# otherwise the guard checks the footprint over the whole angle
# (GUARD_MARGIN_M clearance).
MANEUVER_TURN_FREE_M = 0.30
# If the drive guard blocks continuously for this long (s), the command
# gives up. Short, because whoever says "2 Meter vor" is waiting for an
# answer.
MANEUVER_BLOCKED_S = 1.5
# At most this many lidar points for matching (computing time on the Pi).
MANEUVER_MAX_POINTS = 300

# --- Camera ---------------------------------------------------------------------

CAMERA_ENABLED = True

# Which USB camera is there for what. All cameras found always run; this
# only defines which one carries which name and who evaluates its image.
#
# Each one is found by its USB ID as in `lsusb` -- "vvvv" matches every
# model of the manufacturer, "vvvv:pppp" only exactly one. Not via
# /dev/videoN: the numbers swap after a reboot or replugging, and person
# detection would silently get the wrong image.
#
# A role whose camera is missing keeps being searched for in the background
# -- if the camera reappears after a USB dropout, it continues running.
# Additional USB cameras without a role also run as "usb1", "usb2", ...
#
# fov_deg: horizontal field of view at 640x480 according to the data sheet.
# This is used to map a person in the image to a direction in the lidar --
# measure it if needed.
#
# flip: compensates the mounting orientation. None, "horizontal" (mirror
# left/right), "vertikal" (top/bottom) or "180" (both = upside down). The
# image is rotated on the robot before anyone sees it -- including person
# and pose detection. Adjustable on the settings page.
CAMERA_ROLES = {
    # Orbbec depth camera, color channel. For orientation and driving. The
    # depth channel (2bc5:060f) is not a video device and needs the Orbbec SDK.
    "orientierung": {"usb_id": "2bc5", "label": "Orbbec (Farbbild)", "fov_deg": 66.0,
                     "flip": None},
    # Logitech C270: person detection. was mounted mirrored (29.10.2026); on
    # the tilt servo (18.11.) the raw image is right, the old flip mirrored
    # it and the robot turned away from the person
    "personen": {"usb_id": "046d", "label": "Logitech C270", "fov_deg": 45.0,
                 "flip": None},
}

# Which camera answers under /camera/stream, /camera/snapshot and
# /camera/status (the endpoints without a camera name) and is shown first
# in the app.
CAMERA_DEFAULT = "orientierung"

CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480

# Frames per second in the stream. Higher costs WiFi bandwidth and CPU; with
# a stuttering image over WiFi, rather go down here than lower the
# resolution.
CAMERA_FPS = 15

# what the cameras themselves deliver at most: logitech c270 and orbbec
# (color image) each manage 30 fps at 640x480, in low light the c270 only ~15
CAMERA_HW_MAX_FPS = 30

# capture rate the cameras run at (settings page, reopens the cameras).
# every frame is read and jpeg-encoded even when nobody fetches it, so 30
# cost most of the idle cpu (09.12.2026) and the stream only used 15 anyway;
# CAMERA_FPS only throttles the fetching on top of this
CAMERA_MAX_FPS = 15

# JPEG quality 1..100. Below this the image gets mushy, above it gets large.
CAMERA_QUALITY = 70

# --- Autonomous driving (exploring) ----------------------------------------------
#
# Test 1: the robot drives around randomly, avoiding everything the lidar
# sees. The values come from the sensor check of 28.10.2026
# (robot-protokolle/2026-10-28_sensorcheck): commands are executed with
# ~0.22 s delay and only to 70-90 % -- hence the leisurely pace.

# Cruising speed straight ahead. More than 0.25 m/s is not worth it in a
# room: at 7.5 lidar revolutions per second it would otherwise travel 3-4 cm
# between two scans.
EXPLORE_SPEED = 0.20      # m/s

# Turn rate when turning on the spot. Below 0.4 rad/s the motors do not
# start reliably on the floor.
EXPLORE_TURN_SPEED = 0.6  # rad/s

# Measured from the lidar center. The X3 protrudes ~0.15 m beyond it at the
# front -- so 0.40 m leaves ~25 cm clearance, enough for the braking
# distance at 0.2 m/s plus delay.
EXPLORE_STOP_M = 0.40

# From here on, slow down in front of an obstacle.
EXPLORE_SLOW_M = 0.90

# This much room must be free ahead for it to start driving after turning.
# Larger than EXPLORE_STOP_M, otherwise it stops again right away and
# oscillates.
EXPLORE_GO_M = 0.70

# Half the width of the driving corridor: half the robot width
# (0.245 m / 2) plus safety margin. This way table legs just beside the
# driving line count too.
EXPLORE_HALF_WIDTH_M = 0.20

# If something comes closer than this from the side, the mecanum drive
# gently moves the robot away from it instead of stopping.
EXPLORE_SIDE_M = 0.30

# If something anywhere around comes closer than this (a person steps up),
# it stays put instead of turning into the person.
EXPLORE_NEAR_M = 0.22

# Random changes of direction so that it does not always drive the same
# lane: at the earliest/latest after this many seconds of driving straight.
EXPLORE_WANDER_MIN_S = 4.0
EXPLORE_WANDER_MAX_S = 10.0

# On the floor it only turns ~75 % of what is commanded (sensor check: 90°
# commanded, 65° turned). The turn duration is extended accordingly. Only
# applies as a fallback when the board provides no turn rate -- otherwise
# it turns by measured angle (EXPLORE_TURN_*).
EXPLORE_TURN_FACTOR = 1.3

# Turning by angle: end the turn command this many degrees before the
# target. Command delay and braking ramp turn it a bit further.
EXPLORE_TURN_LEAD_DEG = 8.0

# Upper limit of a measured turn as a multiple of the calculated duration
# -- catches the case where it does not turn (e.g. wedged in).
EXPLORE_TURN_TIME_FACTOR = 2.0

# After turning, it only decides using a lidar revolution that started this
# long after the end of the turn (the robot still coasts briefly).
EXPLORE_COAST_S = 0.25

# A lidar revolution must not be older than this, otherwise it drives blind.
# The real lidar delivers a revolution every ~0.13 s.
EXPLORE_SCAN_MAX_AGE_S = 1.0

# Wait this long for fresh lidar data before the drive ends.
EXPLORE_LIDAR_WAIT_S = 3.0

# If a person stands this close in front of it, it waits first instead of
# turning right away -- maybe the person walks on.
EXPLORE_PERSON_WAIT_S = 2.0

# Total duration of an exploration; 0 = until someone stops it.
EXPLORE_TIMEOUT_S = 0.0

# If something comes closer than EXPLORE_NEAR_M, it waits this long (maybe a
# person who is about to walk on) and then pushes itself free.
EXPLORE_NEAR_WAIT_S = 3.0

# Unsticking: slide in the freest direction without turning (mecanum). Slow
# enough that the rear does not bump anything, long enough to make a
# difference.
EXPLORE_UNSTICK_SPEED = 0.08
EXPLORE_UNSTICK_S = 1.5
# At least this much must be free in the chosen direction (from the lidar
# center; the robot itself extends ~0.15 m to the front and rear) ...
EXPLORE_UNSTICK_FREE_M = 0.45
# ... and below this value it aborts the sliding.
EXPLORE_UNSTICK_STOP_M = 0.30
# This many unsticking attempts in a row without free driving in between,
# then it gives up.
EXPLORE_UNSTICK_MAX = 3
# It must drive straight unobstructed for this long for failed attempts and
# unsticking attempts to start from zero again.
EXPLORE_FREE_RESET_S = 3.0

# Stuck detection: if it drives (command vx at least EXPLORE_STUCK_MIN_VX)
# for this long while the board reports no motion (below
# EXPLORE_STUCK_V_MS) or the lidar image all around changes by more than
# EXPLORE_STUCK_DIST_M (or 2 % of the distance, measurement noise) in at
# most one direction, it is stuck. Must stay below the 3 s of the
# odometry, after which it discards a measurement reporting standstill
# entirely.
EXPLORE_STUCK_S = 1.5
EXPLORE_STUCK_MIN_VX = 0.05
EXPLORE_STUCK_V_MS = 0.02
EXPLORE_STUCK_DIST_M = 0.03

# --- Avoidance (explorer, step F2) -----------------------------------------------
#
# Local avoidance without a map: short memory for points that slip out of
# the field of view, arcs instead of turning in front of obstacles,
# approaching doors and gaps through the middle, detecting being lifted. See
# navigation/avoidance.py.

# Short-term memory: keep lidar points for this long and within this
# radius. The pose is extrapolated from the board velocity, which drifts --
# hence only a few seconds and only nearby points.
AVOID_MEMORY_S = 3.0
AVOID_MEMORY_M = 1.0
# A remembered point is dropped when the lidar now sees this much further in
# that direction (the thing is gone or was a measurement error).
AVOID_CLEAR_M = 0.10

# Outline of the robot around the lidar center (m) for arc planning: the
# same as for the drive guard (ROBOT_*); measure the rear on the robot.
AVOID_FRONT_M = ROBOT_FRONT_M
AVOID_REAR_M = ROBOT_REAR_M
AVOID_HALF_WIDTH_M = ROBOT_HALF_WIDTH_M

# Arc planning: predict this far ahead (s) in these steps. An arc is only
# usable if the outline has at least AVOID_MARGIN_M clearance everywhere
# (larger than GUARD_MARGIN_M, see there).
AVOID_HORIZON_S = 1.2
AVOID_STEP_S = 0.1
AVOID_MARGIN_M = 0.10
# Candidates: turn rates (rad/s) and sideways velocities (m/s).
AVOID_OMEGAS = (-0.6, -0.45, -0.3, -0.15, 0.0, 0.15, 0.3, 0.45, 0.6)
AVOID_VYS = (-0.08, 0.0, 0.08)
# Scoring weights: back onto the chosen heading, clearance to the nearest
# obstacle, speed, range in the direction of travel at the end of the arc,
# smooth steering (jumps in omega), sideways sliding only when needed. Keep
# JERK small, otherwise it always outweighs the heading correction and the
# robot never steers back; SIDEWAYS such that it still slides sideways away
# from obstacles next to it (door frame, chair leg) -- as EXPLORE_SIDE_M
# used to do.
AVOID_WEIGHT_HEADING = 1.0
AVOID_WEIGHT_CLEARANCE = 1.0
AVOID_WEIGHT_SPEED = 0.5
AVOID_WEIGHT_RANGE = 1.5
AVOID_WEIGHT_JERK = 0.2
AVOID_WEIGHT_SIDEWAYS = 0.25
# Up to this distance (m) more clearance or range counts as better.
AVOID_CLEARANCE_GOOD_M = 0.30
AVOID_RANGE_GOOD_M = 2.0

# Gaps and doors: check directions on this grid (degrees). Of a free area it
# takes the middle and directions at least AVOID_GAP_EDGE_DEG away from the
# edge -- not right next to the door frame.
AVOID_GAP_GRID_DEG = 2
AVOID_GAP_EDGE_DEG = 10
# If something is closer than this (door frame, narrow spot), it postpones
# the random change of direction until it is through.
AVOID_NARROW_M = 0.45

# Lift: compare consecutive scans (own motion compensated) in 10° sectors.
# If a sector changes by more than LIFT_JUMP_M, it counts as changed. From
# LIFT_SHARE of changed sectors in LIFT_SCANS scans in a row it counts as
# lifted; set down again when the scans stay below LIFT_STILL_SHARE for
# LIFT_REST_S. A person standing close by covers only ~4 of 36 sectors.
# With a measured pose it compares over LIFT_WINDOW_S instead of from scan
# to scan -- so slow carrying, which the wheels do not report, is noticed
# too.
LIFT_JUMP_M = 0.30
LIFT_SHARE = 0.5
# Three scans in a row (~0.55 s), not two: a bump over a door sill or hard
# braking tilts the lidar for about two scans and is not a lift. This holds
# with a measured pose, where each scan is compared with the one from
# LIFT_WINDOW_S ago and a lift shows in every scan. Without a measured pose
# only consecutive scans can be compared; a steady tilt then only shows
# while it changes, so two must do (LIFT_SCANS_UNMEASURED).
LIFT_SCANS = 3
LIFT_SCANS_UNMEASURED = 2
LIFT_STILL_SHARE = 0.15
LIFT_REST_S = 2.0
LIFT_WINDOW_S = 1.0

# Lift detection, rigid-fit check (navigation/avoidance.py). Before a scan
# counts as "jumped", the old scan is aligned onto the new one. If a rigid
# motion of the robot on the floor explains the change, it was the wheel
# odometry that was wrong (rotation error, wheels spinning while stuck),
# not a lift. A tilted lidar sees floor or ceiling and no longer fits;
# being carried fits, but as a real displacement the wheels did not report.
# Points closer than this (m) to the old scan after alignment count as fitting.
LIFT_FIT_INLIER_M = 0.10
# At least this share of points must fit for the change to count as rigid.
LIFT_FIT_MIN_SHARE = 0.7
# A real displacement (m, within LIFT_WINDOW_S) beyond what the
# wheels reported counts as being carried.
LIFT_CARRY_M = 0.25
# A sector that has points in one scan and none in the other only counts as
# changed if those points are closer than this (m). Far sectors often have
# no echo (window, open door, black furniture) and would flicker.
LIFT_NEAR_M = 3.0

# Detouring while following and during homing (step F3). There is a goal
# there; if the way to it is blocked, it slides past diagonally
# (avoidance.choose_direction). At most LOOKAHEAD_M plus the stop distance
# must be free -- further ahead it will see it again in time. It searches
# up to MAX_DEG beside the goal direction on a grid of GRID_DEG. The side
# chosen last gets a head start of SIDE_DEG (otherwise it oscillates in
# front of wide obstacles), and it keeps EDGE_DEG away from the edge of the
# free area; in narrow passages it takes the middle.
DETOUR_LOOKAHEAD_M = 0.8
DETOUR_MAX_DEG = 75.0
DETOUR_GRID_DEG = 5.0
DETOUR_SIDE_DEG = 20.0
DETOUR_EDGE_DEG = 10.0

# Homing: there may be no room in any direction for this long before it
# gives up. Short, so that a person walking past does not end it.
HOME_DETOUR_WAIT_S = 3.0

# --- Obstacle detection ------------------------------------------------------------

# If the distance between two neighboring points jumps by more than this, a
# new object begins. Grows with distance, because the points lie further
# apart there (1° at 3 m is 5 cm).
OBSTACLE_GAP_M = 0.10

# Only objects within this radius are named -- further away there are too
# few points for a meaningful classification.
OBSTACLE_RANGE_M = 3.0

# Chair and table legs are thin clusters of points in the lidar (2-5 cm).
OBSTACLE_LEG_MAX_M = 0.07

# Human legs are 8-20 cm wide (ankle to calf, with trousers).
OBSTACLE_HUMAN_LEG_MAX_M = 0.25

# From this length and straightness on an object counts as a wall.
OBSTACLE_WALL_MIN_M = 0.60

# --- Person detection (camera) ---------------------------------------------------

# Uses the HOG person detector built into OpenCV -- needs no model from the
# internet. Without OpenCV, everything runs without camera detection.
PERSON_DETECTION_ENABLED = True

# Frames per second for detection. One frame costs ~0.1-0.2 s CPU on the
# Pi 5; more would slow down the lidar and control.
PERSON_DETECT_HZ = 2.0

# Detect on images scaled down to this width: faster, and people in a room
# are large in the image anyway.
PERSON_DETECT_WIDTH = 320

# Minimum weight of the HOG detector. Higher = fewer false alarms, but
# people seen from the side are more likely to be missed.
PERSON_MIN_SCORE = 0.5

# Which camera from CAMERA_ROLES looks for people. If the role is missing
# from CAMERA_ROLES, detection uses the default camera.
PERSON_CAMERA = "personen"

# second pose detection through this fixed camera (CAMERA_ROLES) while the
# healthbot searches for the person or a helper: the orbbec sees 66° against
# the 45° of the c270, so it turns towards people the tilt camera does not
# see yet instead of sweeping blindly. None switches it off
HEALTH_WIDE_CAMERA = "orientierung"
# someone centred only in the wide camera this long (s): the tilt camera
# looks over them (lying low and close), so the check runs on the wide one
HEALTH_WIDE_TAKEOVER_S = 1.5
# the same person in both cameras: bearings at most this far apart (degrees);
# both look straight ahead, so the bearing ties them together
HEALTH_WIDE_MATCH_DEG = 10.0

# --- Object detection (sensors/objects.py) -----------------------------------------
# yolo with 80 coco classes on the hailo, through the logitech c270 (it
# sits on the tilt servo, so it can look down at things on the floor);
# names lidar obstacles in their direction (chair, table, sofa, ...) and
# draws boxes into the object view of the app (/objekte/stream)
OBJECTS_ENABLED = True
OBJECTS_HEF = "/usr/share/hailo-models/yolov8m_h10.hef"
OBJECTS_CAMERA = "personen"
# detections per second while someone needs it, the pose detection shares the chip
# (one detection takes about 27 ms on the hailo-10h)
OBJECTS_HZ = 10.0
# frames per second of the object view; it shows the live image with the
# latest boxes, so it does not wait for the detection
OBJECTS_STREAM_FPS = 15.0
# boxes below this confidence are dropped (0..1); low values bring ghosts,
# high ones miss chairs seen from the side
OBJECTS_MIN_SCORE = 0.4
# images older than this (s) are not computed, the box would be off
OBJECTS_MAX_FRAME_AGE_S = 0.5
# results older than this (s) no longer count, the object may be gone
OBJECTS_MAX_AGE_S = 1.0
# pause before a failed hailo is reopened (s)
OBJECTS_REOPEN_S = 2.0
# how often the idle thread checks whether someone needs it (s)
OBJECTS_IDLE_POLL_S = 0.5
# boxes narrower or lower than this share of the image are dropped
OBJECTS_MIN_BOX = 0.01
# snapshot view (safari): detection stays on this long after the last one (s)
OBJECTS_SNAPSHOT_HOLD_S = 10.0
# keep the model open on the chip between uses (faster start, a bit of power)
OBJECTS_KEEP_WARM = False
# also run while the person detection runs (driving), to name obstacles
OBJECTS_WITH_PEOPLE = True
# a lidar obstacle takes the name of a box up to this far (deg) outside it
OBJECTS_ANGLE_MARGIN_DEG = 3.0

# Where the person boxes come from (sensors/people.py):
# "auto" -- from the pose detection on the Hailo AI chip while it works,
#           otherwise from HOG. Relieves the CPU, and YOLO also finds people
#           who sit, lie or are seen from the side.
# "hog"  -- always OpenCV HOG on the CPU (as before 23.11.2026).
PERSON_DETECT_BACKEND = "auto"

# --- Photos on the map --------------------------------------------------------------
# details in mapping/photos.py: "Foto hier" on /map stores a photo with position
# and heading beside the map (no automatic photos any more, removed 24.11.2026)
MAP_PHOTO_ENABLED = True
# forward camera with the wide view; falls back to the default camera
MAP_PHOTO_CAMERA = "orientierung"
# camera images older than this (s) do not belong to the pose any more
MAP_PHOTO_FRAME_MAX_AGE_S = 0.3

# --- Room and corridor labels --------------------------------------------------------
# details in mapping/labels.py: polygons tapped on /map with a name ("3.18"),
# the emergency report names the place with them ("Notfall in 3.18")
# longest name; a door sign fits easily
MAP_LABEL_NAME_MAX = 40
# shortest side (m) of a rectangle, or the square root of the smallest polygon
# area; smaller ones are a slip of the finger
MAP_LABEL_MIN_SIZE_M = 0.5
# labels per map, keeps the file and the page small
MAP_LABEL_MAX = 200
# corners of one polygon label; a room with alcoves needs a dozen at most
MAP_LABEL_POINTS_MAX = 64

# all-round panorama at a point (mapping/panorama.py): shots per turn (the
# orbbec sees 66 deg, so 12 shots of 30 deg overlap by a third), rest after
# each turn before the photo (s), size relative to the camera image, quality
PANORAMA_SHOTS = 12
PANORAMA_SETTLE_S = 0.6
PANORAMA_SCALE = 0.75
PANORAMA_JPEG_QUALITY = 85
# blending: weight (1 - angle off the shot's axis / half fov) ** power. 1 blends
# across the whole overlap (close objects show twice), 8 only about +-3 deg
# around the seam
PANORAMA_BLEND_POWER = 8
# brightness matching between shots: on/off, expected brightness noise in
# the overlaps (0..255), how far factors may stray from 1, hard limits
PANORAMA_GAIN = True
PANORAMA_GAIN_NOISE = 10.0
PANORAMA_GAIN_SPREAD = 0.1
PANORAMA_GAIN_LIMITS = (0.6, 1.6)
# keep the single shots with their headings beside the panorama
PANORAMA_KEEP_SHOTS = False
# camera from CAMERA_ROLES used until another is chosen on /map; the orbbec
# sees wider (fewer, larger overlaps), the c270 sits on the tilt servo
PANORAMA_CAMERA = "orientierung"
# tilt of the servo camera during a panorama until another is chosen on /map
# (deg, + = up); slightly up shows walls and furniture instead of floor
PANORAMA_TILT_DEG = 15.0
# time for the tilt servo to reach its angle before the first shot (s)
PANORAMA_TILT_WAIT_S = 1.0

# --- 3D map (mapping/room3d.py) ----------------------------------------------------
# depth images counted into blocks in the map frame while the pose is confident;
# shown on /map as a 3d view, stored per map as <name>_3d.npz
MAP3D_ENABLED = True
# record from the start (keeps the depth camera on, its projector draws current
# on the usb hub); otherwise switched on with „3D aufnehmen“ on /map
MAP3D_RECORD = False
# also grow while someone else has the depth camera on (autonomous driving,
# mapping drive), without „3D aufnehmen“
MAP3D_WHEN_DEPTH_ON = True
# block edge (m); smaller = finer but more noise and memory (test branch: 3 cm,
# drawn as round discs along the surface)
MAP3D_VOXEL_M = 0.03
# depth images per second that go into the map (> 0; the camera evaluates DEPTH_HZ)
MAP3D_HZ = 2.0
# use every n-th pixel of the depth image; 2 gives about 1 point per block at 3 m
MAP3D_PIXEL_STEP = 2
# measuring range used (m): closer the astra sees nothing, farther it gets noisy
MAP3D_MIN_M = 0.5
MAP3D_MAX_M = 3.0
# heights kept (m above the floor): the floor itself, up to below the ceiling
MAP3D_MIN_HEIGHT_M = -0.03
MAP3D_MAX_HEIGHT_M = 2.2
# a block is shown once this many images saw it; filters single noisy pixels
MAP3D_MIN_HITS = 3
# no images while turning faster than this (rad/s): walls would smear
MAP3D_MAX_OMEGA = 0.35
# depth images older than this (s) are skipped, the pose no longer fits
MAP3D_MAX_FRAME_AGE_S = 0.3
# upper limit of blocks per map (memory on the pi, size of the download)
MAP3D_MAX_VOXELS = 800_000
# write the file at most this often while recording (s), and on shutdown
MAP3D_SAVE_S = 30.0
# colour for the blocks: the orbbec's own colour image, it is lined up with the
# depth image like the overlay view (DEPTH_OVERLAY_SHIFT_PX / ZOOM); None = no colour
MAP3D_COLOR_CAMERA = "orientierung"
# colour and depth image at most this far apart in time (s), else no colour
MAP3D_COLOR_MAX_DT_S = 0.15
# a block's colour averages over about this many images (light, auto exposure)
MAP3D_COLOR_AVG_N = 8
# no surface direction across depth jumps larger than this per pixel step (m):
# that is an edge or a gap, not a surface
MAP3D_NORMAL_MAX_JUMP_M = 0.04
# raw recording for the surface model (scripts/build_mesh.py): images per
# session at most (about 100 kB each with colour), and images waiting for the sd card
MAP3D_RAW_MAX_FRAMES = 3000
MAP3D_RAW_QUEUE = 20
# on shutdown wait this long (s) for queued raw images to be written
MAP3D_RAW_DRAIN_S = 3.0
# live stream to a pc (scripts/build_mesh.py --live): images waiting per pc,
# and how often (s) a status line is sent while no image comes
MAP3D_LIVE_QUEUE = 8
MAP3D_LIVE_STATUS_S = 2.0
# the stream waits at most this long (s) for an image before looking again
MAP3D_LIVE_WAIT_S = 0.5

# --- 3D scan: drives through a known map until a share of its walls is in the
# 3d map (mapping/coverage_scan.py) ---
# share (%) the /map page suggests, and the time limit (min): default and most
COVERAGE_DEFAULT_PCT = 80.0
COVERAGE_MAX_MIN = 20.0
COVERAGE_MAX_MIN_LIMIT = 120.0
# free passages narrower than this (m) are cut off: lidar streaks through doors
# and windows, gaps the robot does not fit through anyway
COVERAGE_OPEN_M = 0.25
# wall cells within this distance (m) of the reachable free area are scan targets
COVERAGE_WALL_REACH_M = 0.15
# a wall cell counts as seen with 3d blocks this close (m) above the floor
# plane at least COVERAGE_MIN_Z_M high (the floor itself does not count)
COVERAGE_SEEN_TOL_M = 0.10
COVERAGE_MIN_Z_M = 0.15
# candidate spots: grid step (m), room to the nearest wall (m), at most this many
COVERAGE_CANDIDATE_STEP_M = 0.4
COVERAGE_CLEARANCE_M = 0.35
COVERAGE_MAX_CANDIDATES = 400
# rays per spot and how far they count (m): within MAP3D_MAX_M, where the depth
# camera is still accurate; samples along a ray in map cells (below 1 so no
# thin wall is jumped over)
COVERAGE_RAYS = 90
COVERAGE_RANGE_M = 2.5
COVERAGE_RAY_STEP = 0.7
# a spot is worth driving to if at least this many rays hit unseen walls; the
# score halves at this distance (m)
COVERAGE_MIN_GAIN = 4
COVERAGE_DISTANCE_SCALE_M = 2.0
# no new spot this close (m) to one already scanned or not reached
COVERAGE_VISITED_M = 0.6
# closer than this (m) it looks around without driving
COVERAGE_ARRIVE_M = 0.3
# turning around in steps (deg) with a pause (s) after each: the 3d map takes
# no images while turning fast and needs MAP3D_MIN_HITS images per block. steps
# a bit below the depth camera's 58 deg so neighbouring views overlap
COVERAGE_TURN_STEP_DEG = 50.0
COVERAGE_DWELL_S = 1.0
# correction rounds per turning step: none, a few degrees off do not matter
# (the 3d map takes the heading from the localization), each round costs ~1 s
COVERAGE_TURN_CORRECTIONS = 0
# images per second for the 3d map while scanning (MAP3D_HZ otherwise): one per
# localization tick (NAV_LOCALIZATION_HZ), so a pause yields enough images
COVERAGE_MAP3D_HZ = 4.0
# wait for the depth camera at the start (s), and for the pose when it got unsure
COVERAGE_WARMUP_S = 2.0
COVERAGE_LOST_WAIT_S = 20.0
# give up after this many spots in a row that were not reached
COVERAGE_MAX_FAILURES = 3
# how often (s) it looks whether a drive or turn is done
COVERAGE_POLL_S = 0.1
# wall points sent to /map for drawing, at most
COVERAGE_DRAW_MAX = 3000

# --- Camera tilt servo (person camera, up and down) ------------------------------
# details in sensors/camera_tilt.py. servo on the expansion board, moved with
# rosmaster_lib's set_pwm_servo (ports s1..s4)
CAMERA_TILT_ENABLED = True
CAMERA_TILT_CHANNEL = 1
# servo angle (0..180) at which the camera looks horizontally, and whether
# larger servo angles tilt it up (+1) or down (-1); check both on the robot
CAMERA_TILT_SERVO_CENTER_DEG = 90
CAMERA_TILT_SERVO_SIGN = 1
# tilt range (deg, up positive); the servo test went from 60 to 120, up to
# +60 (servo 150) on request so the camera can look up at standing people
CAMERA_TILT_MIN_DEG = -30.0
CAMERA_TILT_MAX_DEG = 60.0
# tilt at startup and where auto mode returns to when nobody is in view
CAMERA_TILT_HOME_DEG = 0.0
# servo moves at most this fast (deg/s): no jerk in the picture, and small
# current steps on the board instead of one big one (usb dropouts on the x3)
CAMERA_TILT_SPEED_DEG_S = 60.0
# update rate while moving: at 50 hz the servo gets about 1 degree per update
# and moves smoothly instead of in visible jumps (only changes are sent)
CAMERA_TILT_HZ = 50
# auto mode: keep the head of the person in question at this height in the
# image (0 top .. 1 bottom); room above it for raised arms (gestures).
# during the health check no gestures matter: the face goes to
# CAMERA_TILT_FACE_Y, the middle, where the check looks at it
CAMERA_TILT_AUTO = True
CAMERA_TILT_HEAD_Y = 0.3
CAMERA_TILT_FACE_Y = 0.5
# no correction within this band (share of the image height): pose noise
CAMERA_TILT_DEADBAND = 0.06
# share of the measured error corrected per new image; the image is already
# old when the pose arrives, more would overshoot
CAMERA_TILT_GAIN = 0.5
# keypoints (nose, eyes) count from this confidence on
CAMERA_TILT_KP_MIN = 0.4
# without head keypoints: the head centre lies this share of the box height
# below its top; a box top above this (share of the image) is cut off, the
# head is then taken as being at CAMERA_TILT_HEAD_ABOVE_Y (above the picture)
CAMERA_TILT_HEAD_BOX_SHARE = 0.08
CAMERA_TILT_BOX_TOP_CUT = 0.01
CAMERA_TILT_HEAD_ABOVE_Y = -0.05
# nobody in view for this long (s): auto mode turns back to the home tilt,
# slowly so a person stepping back into view is not lost again
CAMERA_TILT_RETURN_S = 4.0
CAMERA_TILT_RETURN_SPEED_DEG_S = 10.0
# image height / width of the person camera, for its vertical field of view
CAMERA_TILT_ASPECT = 0.75

# Horizontal field of view in degrees for cameras without their own entry in
# CAMERA_ROLES (CSI camera, additional USB cameras).
CAMERA_FOV_DEG = 60.0

# --- Body pose (Hailo-10H) ---------------------------------------------------------

# Gestures need the body keypoints (shoulders, wrists ...), not just a box.
# The model runs on the AI HAT+ 2 and costs the CPU almost nothing --
# important, because CPU load spikes trigger USB resets on the X3.
POSE_ENABLED = True

# Shipped with the Hailo package (hailo-models). Expects 640x640 RGB.
# yolov8m_pose_h10.hef next to it gives steadier keypoints but is slower;
# compare both on the robot with scripts/bench_pose.py before switching.
POSE_HEF = "/usr/share/hailo-models/yolov8s_pose_h10.hef"

# Frames per second. The camera delivers 15; waving needs ~10 so that an
# up-down motion spans several frames.
POSE_HZ = 10.0

# Minimum score from which a detection counts as a person (0..1).
POSE_MIN_SCORE = 0.5

# Keypoints below this confidence count as "not seen" -- hidden hands
# should not trigger a gesture.
POSE_KP_MIN_CONF = 0.4

# Open the Hailo at server start and keep it open, instead of opening it
# only when gesture control starts and releasing it afterwards. Opening is
# a load spike that can reset the USB hub on the X3 -- then the board was
# gone ("Keine Verbindung zum Antrieb"), exactly at the moment the
# interaction was supposed to start. At server start the robot is standing
# still, and it only happens once. False releases the chip when the
# interaction is off (e.g. for hailo-apps).
POSE_KEEP_WARM = True

# Camera images older than this are not evaluated by the pose detection.
# After a USB dropout the camera can deliver the last image again and again;
# evaluating it would keep a person "visible" who has long moved on.
POSE_MAX_FRAME_AGE_S = 0.5

# --- Gestures ----------------------------------------------------------------------

# How far back to look to see movements (waving, swiping).
GESTURE_WINDOW_S = 1.5

# Follow (one arm above the head) must be held this long -- otherwise
# every hair adjustment triggers it.
GESTURE_HOLD_S = 1.0

# Stop (both arms up) should act quickly, hence shorter.
GESTURE_STOP_HOLD_S = 0.4

# Share of frames in the hold period that must show the posture.
# Not 100 %: single frames with a lost wrist are normal.
GESTURE_SHARE = 0.8

# Waving (come here): minimum number of direction reversals of the wrist in
# the window and minimum amplitude, measured in shoulder widths (thus
# independent of the person's distance).
GESTURE_WAVE_REVERSALS = 2
GESTURE_WAVE_AMPLITUDE = 0.35

# Swiping (go away): the hand must move outward sideways by this many
# shoulder widths.
GESTURE_SWIPE_DISTANCE = 1.0

# After a detected gesture, no new one for this long -- a held gesture
# should not trigger again every second.
GESTURE_PAUSE_S = 2.0

# Debouncing the moving gestures (come here, go away). When walking the
# arms swing along, and from behind or while walking the person's size
# changes -- to the detection that looked too often like waving or swiping
# (while following it switched without a clear sign). So they only count
# if ...
#
# ... the person is standing roughly in place: size (shoulder width) between
# the start and end of the window differs by at most this factor ...
GESTURE_STILL_SIZE = 1.2
# ... and the shoulder center has moved at most this many shoulder widths;
GESTURE_STILL_DRIFT = 0.8
# ... the robot itself is standing still (its own driving and turning blur
# the image and shift the person): limits for the command currently being
# driven in m/s and rad/s;
GESTURE_ROBOT_STILL_V = 0.05
GESTURE_ROBOT_STILL_W = 0.3
# ... and the gesture was detected in this many evaluations in a row.
GESTURE_CONFIRM = 2
# In addition, the face (nose) must be visible in GESTURE_SHARE of the
# frames: whoever turns their back to the robot is not giving it a sign.
# STOP and FOLLOW (held postures) are exempt from this -- STOP must always
# work.

# --- Interaction (follow, come here, go away) --------------------------------------

# Desired distance when following. 1 m: close enough not to lose the
# person, far enough that they do not feel crowded.
FOLLOW_DISTANCE_M = 1.0

# Maximum speed when following. Leisurely walking is ~1 m/s; the robot does
# not have to keep up, it catches up when the person stops.
FOLLOW_MAX_SPEED = 0.30

# Only slowly backwards -- it is less careful when moving towards the rear.
FOLLOW_REVERSE_SPEED = 0.12

# Controller: speed per meter of distance error and turn rate per radian of
# angle error.
FOLLOW_KP_V = 0.6
# 1.2 instead of 1.5: the camera delivers the angle with ~0.1-0.2 s delay;
# tuned too aggressively it overshoots and oscillates (29.10.2026).
FOLLOW_KP_W = 1.2
FOLLOW_MAX_OMEGA = 0.8

# Smoothing of the camera angle (0..1, share of the new value per frame).
# The keypoints jitter by a few degrees from frame to frame; unsmoothed this
# turns into a twitching turn rate.
FOLLOW_ANGLE_SMOOTHING = 0.4

# Below this angle error (degrees) it does not correct -- the transition is
# continuous (the controller computes from the edge of the dead band), so
# that it does not jerk.
FOLLOW_ANGLE_DEADBAND = 3.0

# Within this distance error it stays put -- otherwise it jerks back and
# forth with every breath of the person.
FOLLOW_DEADBAND_M = 0.10

# Only drive straight when the person is roughly in front; otherwise turn
# first (otherwise it drives past them at an angle).
FOLLOW_MAX_ANGLE_DRIVE = 25.0
# Full speed up to this angle, gradually less above it up to
# FOLLOW_MAX_ANGLE_DRIVE -- previously vx jumped hard between 0 and full at
# the limit, which jerked and strained the power supply.
FOLLOW_FULL_ANGLE = 10.0

# If the person disappears only briefly (one or two frames without
# detection), it keeps coasting with the last command for this long instead
# of braking hard and starting again right away. Then it stops. The last
# good lidar distance also stays valid for this long if there is briefly no
# point in the person's direction.
FOLLOW_HOLD_S = 0.5

# Distance to the person from the lidar cluster instead of the smallest
# value within the box's angle: a chair or table in front of the person
# would otherwise be read as their distance, and the robot would stand
# still while they walk on. Clusters (navigation/obstacles.py) are searched
# within the box's angular range, widened by this margin -- camera and lidar
# do not see at exactly the same time; when turning this shifts by a few
# degrees.
FOLLOW_CLUSTER_EDGE_DEG = 5.0
# If a cluster deviates by more than this from the last good distance, it
# is probably not the person (at a walking pace of 0.3 m/s they cover at
# most ~0.3 m in FOLLOW_CLUSTER_GOOD_S). Only applies while the last good
# distance is younger than FOLLOW_CLUSTER_GOOD_S.
FOLLOW_CLUSTER_JUMP_M = 0.5
FOLLOW_CLUSTER_GOOD_S = 1.0

# If something was very close (EXPLORE_NEAR_M), it stays put for this long
# after it is clear -- otherwise it flickers at the boundary between
# stopping and driving.
FOLLOW_NEAR_HOLD_S = 0.5

# The person may be out of the image for this long before it searches, and
# it searches for this long (turning in the direction where they
# disappeared). 0 = until it sees someone again; cancel with stop or
# "Robi, gute Nacht".
FOLLOW_LOST_S = 2.0
FOLLOW_SEARCH_S = 0.0
# When searching, alternate between turning and holding still (s): during
# the turn the camera image blurs and pose detection misses the person.
# 1.2 s at EXPLORE_TURN_SPEED (0.6 rad/s) is about 40°, less than the field
# of view of the C270 -- so there is no gap in the all-round view.
FOLLOW_SEARCH_TURN_S = 1.2
FOLLOW_SEARCH_PAUSE_S = 0.8

# Come here: approach up to this distance, then stop.
COME_HERE_DISTANCE_M = 0.70

# Go away: back off this far, at this speed.
GO_AWAY_DISTANCE_M = 1.0
GO_AWAY_SPEED = 0.15

# Come here/go away end after this time at the latest, even if the goal has
# not been reached -- no behavior should run forever.
INTERACTION_BEHAVIOR_MAX_S = 20.0

# If the tracked person shifts by more than this angle in one frame, it is
# probably someone else -- then gesture detection starts over.
INTERACTION_JUMP_DEG = 15.0

# Soft start (s): when the interaction is switched on, at first only pose
# detection warms up, the robot stands still and stays silent. Then it says
# the start sentence ("Jetzt folge ich dir.") and only starts driving when
# the sentence is finished. On 03.11. pose detection, speech and motors
# started in the same second, and the USB supply collapsed. 0 = immediately.
INTERACTION_STARTUP_S = 5.0

# --- Whom it follows (interaction/target.py) ---------------------------------------
# A tracker assigns the people from frame to frame. They are not told
# apart -- whoever was briefly out of the image is the target again on
# coming back.

# If the followed person is not visible for this long (s), it follows
# another person in the image (the one closest to the last angle). Covered
# for less time, e.g. by someone walking past: it waits for them.
TARGET_SWITCH_S = 1.0

# Angular window around the predicted position within which a detection may
# be assigned to the track (grows with uncertainty up to three times).
TARGET_GATE_DEG = 15.0

# A track without a measurement is kept (predicted) for this long before it
# is discarded.
TARGET_TRACK_HOLD_S = 1.5

# The box height may change at most this much between prediction and
# measurement (ratio small/large), otherwise it is not the same track.
TARGET_HEIGHT_RATIO = 0.6

# If the person disappears closer than this many degrees to the image edge,
# they have almost certainly walked out sideways -- then it already searches
# after FOLLOW_LOST_EDGE_S instead of FOLLOW_LOST_S. In the middle of the
# image the longer period remains (there it is more likely a brief
# occlusion).
TARGET_EDGE_DEG = 8.0
FOLLOW_LOST_EDGE_S = 0.7

# When searching, it turns towards a lidar person cluster (two legs) instead
# of turning on blindly. If the cluster is in the image, it waits this long
# for the camera; if the camera sees nobody there, it keeps turning as
# usual.
TARGET_HINT_S = 1.5

# --- Diagnostics (page /diagnose) ------------------------------------------------
# How often the fast measurements run (battery, USB over-current counter,
# device state) and how often the slow ones (temperature, vcgencmd, kernel
# log, process list). The slow ones start subprocesses -- every second would
# be unnecessary load on a Pi whose USB suffers from load spikes anyway.
DIAG_INTERVAL_S = 1.0
DIAG_SLOW_S = 5.0

# Battery thresholds for the X3's 3S battery (full 12.6 V). Below 11.1 V the
# motors' inrush current is enough to make the 5 V dip briefly; below
# 10.5 V the battery gets damaged and the board keeps disconnecting.
BATTERY_WARN_V = 11.1
BATTERY_CRITICAL_V = 10.5
# autonomous drives slow down only when the battery stays below
# BATTERY_WARN_V this long (s): the voltage dips briefly when the motors
# start (robot test: one dip at 12.2 V at rest halved the speed)
BATTERY_LOW_HOLD_S = 6.0

# If the voltage falls this far below the maximum of the last minute, it
# counts as a voltage dip (typically: motors starting at the same time).
VOLTAGE_DROP_V = 0.6

# From this CPU temperature on the page warns. The Pi 5 throttles itself at
# 85 °C -- you should see it before that (on 28.10. a build ran up to
# 83 °C).
TEMP_WARN_C = 75.0

# Above this clock speed USB resets occurred on the X3, see docs/hardware.md.
CPU_MAX_MHZ = 2000

# A problem counts as over when it has not occurred for this long.
PROBLEM_WINDOW_S = 600.0

# After server start, lidar and cameras need a few seconds until the first
# data. Until then "delivers nothing" does not count as a problem yet.
DIAG_STARTUP_S = 15.0

# The server keeps this many log lines and events in memory.
DIAG_LOG_LINES = 1000
DIAG_EVENTS = 300

# Battery history: one point per fast measurement, this many points (30 min).
DIAG_BATTERY_POINTS = 1800

# At start, look back this far in the kernel log (USB disconnects that
# happened before server start, e.g. during boot).
DIAG_KERNEL_LOOKBACK_S = 3600.0

# --- Crash capture (since 29.10.) ---
# "Random crashes" could not be attributed so far: was it the server
# (error, memory, SSH closed), the whole Pi (reset, power) or just a hang?
# For this, the diagnostics record in this folder what survives a crash:
# run log, server log, stack dumps.
DIAG_FOLDER = Path.home() / ".rosmaster" / "diagnose"

# The run log (laeufe.json) keeps this many server runs.
DIAG_RUNS = 20

# Size of one server log file; two old files are kept in addition.
DIAG_LOGFILE_BYTES = 2_000_000

# Event loop pulse: every DIAG_PULSE_S the server checks how punctually it
# was woken up. If it is more than DIAG_HANG_S late, something has blocked
# the loop (then the emergency stop does not react either). If the pulse
# stops entirely for DIAG_BLOCKED_S, the diagnostics write down what the
# loop is currently stuck on.
DIAG_PULSE_S = 0.5
DIAG_HANG_S = 1.0
DIAG_BLOCKED_S = 3.0

# From here on the diagnostics warn: little free memory (otherwise the
# kernel kills the largest process -- usually the server) and too many open
# files (a leak that eventually makes every open fail).
DIAG_MEMORY_WARN_MB = 200
DIAG_FILES_WARN = 800

# A hanging browser must not hold up the status messages to everyone else:
# whoever has not accepted anything after this many seconds is dropped.
WS_SEND_TIMEOUT_S = 2.0

# Background loops catch errors and keep running. So that an error that
# occurs on every tick does not flood the log, it appears at most this
# often.
LOOP_ERROR_LOG_S = 10.0

# USB storm: this many over-current messages per minute *while standing* are
# no longer inrush current but a persistent fault in the power supply of the
# USB ports. On 29.10. there were 300-400 per minute while idle.
USB_STORM_PER_MIN = 20

# --- Drive recorder (recording.py, since 03.11.) ----------------------------
# Keeps the last seconds of a drive (lidar revolutions, drive commands,
# board velocity, states) in memory. Only "Fahrt speichern" in the app
# writes them to the SD card; evaluate them with scripts/replay.py.
RECORDING_ACTIVE = True
# One minute is enough to see the situation before an error and needs about
# 10 MB of memory (450 lidar revolutions with ~360 points each).
RECORDING_BUFFER_S = 60.0
RECORDING_FOLDER = Path.home() / ".rosmaster" / "aufzeichnungen"
# One file is a few hundred KB compressed; older ones are deleted.
RECORDING_MAX_FILES = 20

# --- Test runs (testrun.py, since 04.11.) -----------------------------------
# The /tests page starts measurement runs for the microphone, lying and
# person detection. They collect data that is uploaded to the "testdaten"
# branch afterwards and evaluated on a computer. They never drive, except
# the motor-noise test "mikro_fahrt", which spins the wheels on the stand.
TESTS_FOLDER = Path.home() / ".rosmaster" / "tests"
# 5 samples per second are enough for pose (10 Hz) and level, and a run
# stays at a few hundred KB of JSON.
TESTS_RATE_HZ = 5.0
# Time between announcement and measurement, to lie down or stand up.
TESTS_LEAD_S = 6.0
# Keep listening this long after the last microphone step: Vosk reports a
# sentence only after the speaking pause.
TESTS_TAIL_S = 2.0
# Images per run and camera (JPEG, ~40 KB each); more bloats the repo.
TESTS_MAX_IMAGES = 16
# audio recording at most this long (16 kHz mono = 32 KB/s, 4 min ~ 8 MB),
# the motor-noise test with its 12 phases takes about 3.5 min
TESTS_WAV_MAX_S = 240.0
# Wait at most this long for an announcement to end.
TESTS_VOICE_WAIT_S = 10.0
# Lidar revolutions older than this count as missing (as in the health check).
TESTS_SCAN_MAX_AGE_S = 1.0
# wheel speeds of the motor-noise test "mikro_fahrt" (robot on its stand,
# wheels in the air), fast = autonomous top speed since that is when
# "Robi, stopp" matters most
TESTS_MOTOR_SLOW_MS = 0.15
TESTS_MOTOR_FAST_MS = 0.35
TESTS_MOTOR_OMEGA = 1.0  # rad/s, turning on the spot
# renew the drive command this often, the dead man's switch stops after 0.5 s
TESTS_MOTOR_KEEPALIVE_HZ = 10.0
TESTS_NOTE_MAX_CHARS = 2000
# GitHub token (fine-grained, only "Contents: read and write" for this
# repo). Lives only on the Pi, never in the repo; instructions on /tests.
TESTS_GIT_TOKEN_FILE = Path.home() / ".rosmaster" / "github_token"
# None = the https address of "origin" of the repo the server runs from.
TESTS_GIT_URL = None
# Own branch, so measurement data never ends up in main or the working tree.
TESTS_GIT_BRANCH = "testdaten"
TESTS_GIT_TIMEOUT_S = 60.0
TESTS_GIT_AUTHOR = "ROSMASTER X3"
TESTS_GIT_EMAIL = "rosmaster@localhost"
# upload every finished run and health check right away, so the data can be
# read on GitHub without the robot; without a token the record just stays local
TESTS_GIT_AUTO_UPLOAD = True

# --- Music ("MUKKE") ----------------------------------------------------------------

# YouTube links from the app are played with mpv on the USB speaker, audio
# only. Prerequisites on the Pi:
#   sudo apt install mpv
#   robot/.venv/bin/pip install -U yt-dlp
# yt-dlp from pip instead of apt: YouTube keeps changing things, and the
# version from the package sources is usually too old to still play.
MUKKE_ENABLED = True

# Output device for mpv. In ALSA the USB speaker is called "UACDemoV10"
# (see `aplay -l`). plughw instead of hw: converts sample rate and format
# that the speaker cannot handle itself. "auto" uses the default device.
MUKKE_AUDIO_DEVICE = "alsa/plughw:CARD=UACDemoV10,DEV=0"

# Music volume in percent (0..100), as a share of VOLUME.
# Adjustable in the app.
MUKKE_VOLUME = 60

# --- Sound ---------------------------------------------------------------------

# Master volume in percent (0..100): the single slider for everything that
# comes out of the speaker (voice and music). Computed in software; the
# speaker's mixer is fixed at SOUND_MIXER. Adjustable on the settings page.
# Quieter also means: less current on the Pi's USB.
VOLUME = 70

# Hardware mixer of the speaker (amixer) in percent. Always stays the same,
# so that there is only one slider (VOLUME).
SOUND_MIXER = 100

# --- Voice (USB speaker) ------------------------------------------------------
# Speech output via the USB speaker "UACDemoV1.0". See docs/interaction.md
# and docs/hardware.md (setup).

# Can be switched off, e.g. during a lecture, without touching the code.
VOICE_ENABLED = True

# emergency voice for a sentence without a clip while the cloud does not
# answer: robotic, but no warning gets lost. piper was dropped on 09.12.,
# the cloud voice below is the only real voice
VOICE_ESPEAK = "espeak-ng"

# ALSA device via the card name instead of the number: the number changes
# when USB devices re-register after a voltage dip.
# "plughw" converts sample rate and channels as needed.
VOICE_DEVICE = "plughw:CARD=UACDemoV10,DEV=0"

# the robot's voice: a neural azure voice. every sentence is cached on the
# robot after the first time, so it plays instantly and offline too. new
# sentences need a key in VOICE_CLOUD_SECRETS_PATH (see docs/hardware.md);
# without one only cached clips play (scripts/render_voice.py on the pc).
# False: never ask azure, cache only
VOICE_CLOUD_ENABLED = True
# {"key": "...", "region": "westeurope"}; gitignored. AZURE_SPEECH_KEY and
# AZURE_SPEECH_REGION in the environment win over the file
VOICE_CLOUD_SECRETS_PATH = Path(__file__).resolve().parents[2] / "voice-secrets.json"
# warm, natural german female voice; alternatives: "de-DE-KatjaNeural"
# (clear, a little more formal), "de-DE-AmalaNeural" (younger, friendly)
VOICE_CLOUD_VOICE = "de-DE-SeraphinaMultilingualNeural"
# speaking style if the voice has one (e.g. "friendly", "cheerful"); voices
# without styles ignore it. None = neutral
VOICE_CLOUD_STYLE: str | None = None
# a little slower than normal: the small speaker and motor noise eat syllables
VOICE_CLOUD_RATE = "-5%"
VOICE_CLOUD_PITCH = "+0%"
# silence after each sentence (ms); the service adds about half a second
# otherwise, which only delays the next sentence
VOICE_CLOUD_TAIL_MS = 150
# no audio within this time (s): espeak-ng speaks this sentence, the
# download still finishes into the cache. streaming usually starts after
# 0.3-0.8 s; espeak sounds bad, so waiting a little longer is worth it
VOICE_CLOUD_TIMEOUT_S = 3.0
# a stream that stops delivering for this long (s) ends the sentence
VOICE_CLOUD_STALL_S = 3.0
# after a failure the cloud is skipped for this long (s): offline, every
# sentence would otherwise wait for the timeout first
VOICE_CLOUD_RETRY_S = 60.0
# downloads at the same time (queued sentences are fetched in advance)
VOICE_CLOUD_PARALLEL = 3
# rendered sentences live here (raw 24 khz pcm, about 50 kb per second of speech)
VOICE_CLOUD_CACHE = Path.home() / ".rosmaster" / "stimme_cache"
# size limit (mb); the sentences not said for longest are deleted first
VOICE_CLOUD_CACHE_MB = 200
# sentences remembered for the warm-up after a change of voice or rate
VOICE_CLOUD_PHRASEBOOK_MAX = 500
# fixed sentences (names of config settings) rendered in advance on every
# start while online, so the important ones work offline from the first time
VOICE_CLOUD_PRELOAD = (
    "SPEECH_WAKE_REPLY", "HEALTH_QUESTION", "HEALTH_QUESTION_HELP", "HEALTH_ANNOUNCE_HELP",
    "HEALTH_ANNOUNCE_OK",
)
# pause (s) between two sentences of the warm-up, to leave the line to live ones
VOICE_CLOUD_PRELOAD_GAP_S = 0.5

# No more sentences than this wait in line -- otherwise the robot is still
# talking about something that is long over. Older ones are dropped.
VOICE_MAX_QUEUE = 3

# The same sentence is not repeated within this time (e.g. when the person
# is lost and found again several times in a row).
VOICE_REPEAT_S = 4.0

# Longer texts are cut off; the app should not have novels read aloud.
VOICE_MAX_CHARS = 300

# No sentence may block the speech thread for longer than this.
VOICE_TIMEOUT_S = 20.0

# For this long after the end of a sentence the voice still counts as
# "speaking": reverberation in the room and buffering in the speaker --
# speech recognition should not take that as input.
VOICE_TAIL_S = 0.4

# Announcement: speak live from the app (laptop/phone microphone) through
# the robot's speaker (WebSocket /sprache/durchsage). If no audio arrives
# for this long (s), it counts as finished and the speaker is released ...
ANNOUNCE_PAUSE_S = 2.0
# ... and no more than this much (s) audio is buffered. If the announcement
# was queued behind a sentence, the beginning is dropped instead of it
# lagging seconds behind permanently.
ANNOUNCE_MAX_BUFFER_S = 0.5
# aplay buffer (µs). Smaller = less delay, but every WiFi stutter becomes
# audible.
ANNOUNCE_APLAY_BUFFER_US = 200000

# --- Speech commands (USB microphone, Vosk) ---------------------------------------
# See interaction/speech.py and docs/interaction.md. Without vosk/sounddevice,
# model or microphone, recognition is off; the server runs anyway.
SPEECH_ENABLED = True

# Small German Vosk model (~45 MB, runs on the Pi's CPU).
# Download: see docs/hardware.md.
SPEECH_MODEL = "~/vosk-model-small-de-0.15"

# None = search automatically (by SPEECH_MICROPHONE_NAMES), otherwise part
# of the device name (str) or the sounddevice device number (int).
SPEECH_MICROPHONE = None

# Order = preference. Only plugged-in USB microphones: the FongLun
# ("USB Microphone", hw:5 on 03.11.) or C-Media ("USB PnP Sound Device").
# The camera microphones are deliberately not included: the C270's sounds
# so bad that Vosk understands hardly anything -- better deaf and honestly
# "kein Mikrofon" in /sprache/status than half hearing.
SPEECH_MICROPHONE_NAMES = ("USB Microphone", "USB PnP", "C-Media", "Microphone")

# The automatic search never takes devices with these name parts, even if
# an entry above matches (such as "Webcam Microphone"). An explicitly set
# SPEECH_MICROPHONE still applies.
SPEECH_MICROPHONE_NEVER = ("C270", "Logi", "WebCam", "ORBBEC", "Depth Sensor")

# The robot's name. Vosk does not know "robi" as a word; depending on
# pronunciation it hears one of the variants. Only those in the model are
# used.
SPEECH_WAKE_WORD = "robi"
SPEECH_WAKE_WORD_VARIANTS = ("robbie", "robby", "roby", "robi", "ruby", "rubi", "robin")

# a lone "Robi" wakes the robot ("Ja?") and the next command needs no name;
# off: vosk squeezes every noise into a lone "ruby"/"robin", the robot kept
# answering "Ja?" to nobody (07.12.: 37 times in 45 min). commands still need
# the name in the same sentence ("Robi folgen")
SPEECH_WAKE_ALONE = False

# For this long (s) after a lone "Robi", the command alone is enough.
SPEECH_WAKE_WINDOW_S = 5.0

# "Stopp"/"halt" also works without the name: stopping must never fail
# because the name was missed. A false stop does no harm.
SPEECH_STOP_WITHOUT_WAKE_WORD = True

# "La-da-da" plays this song via MUKKE. Without wake word: whoever sings
# "la da da" wants music -- and a false alarm does not drive anywhere. Only
# the video address, without &list=...: the song, not the whole playlist.
SPEECH_LADADA_URL = "https://www.youtube.com/watch?v=j-S_w3tK3dw"
SPEECH_LADADA_WITHOUT_WAKE_WORD = True

# "Robi, Beatbox" plays this song (with wake word, like the other commands).
SPEECH_BEATBOX_URL = "https://www.youtube.com/watch?v=EfSp8EjZikE"

# With a fixed grammar, Vosk turns every noise into an allowed sentence:
# music, TV and conversations became "robbie hallo" and switched the
# interaction on. So a sentence only counts if Vosk is at least this
# confident (0..1) about every word ...
SPEECH_MIN_CONFIDENCE = 0.7
# ... and at most this share of the words was unknown ([unk]). More means:
# someone was talking, and "komm" was just one word in it.
SPEECH_MAX_UNK_SHARE = 0.5
# ... and at most this many further words came besides the wake word and
# the phrase. On 03.11. noise turned into "robin hallo hause zu weg ruby"
# (-> go away); a spoken command is exactly one grammar sentence.
SPEECH_MAX_EXTRA_WORDS = 0
# Uncertain input only lets stop through. When tuning, "konfidenz" and
# "zuletzt_verworfen" in /sprache/status help.

# While music is playing, the microphone hears the song too. Then a command
# only counts with "Robi" and with this higher confidence (stop and
# "Musik aus" always).
SPEECH_MIN_CONFIDENCE_MUSIC = 0.85

# Microphone cleaning before recognition (interaction/audio_filter.py).
# The mic tests of 05.11. showed a hum below 100 Hz louder than the voice,
# motor rumble below 50 Hz and a quiet voice; the filter keeps only the
# speech band, suppresses steady noise and levels the voice.
SPEECH_FILTER_ENABLED = True
# Kept band (Hz) and the width of its soft edges. Hum, DC and motor rumble
# lie below, hiss above; Vosk works at 16 kHz and needs little above 4 kHz.
SPEECH_FILTER_LOW_HZ = 200.0
SPEECH_FILTER_HIGH_HZ = 4500.0
SPEECH_FILTER_EDGE_HZ = 80.0
# Noise estimate: minimum over this window (s). A new noise (motor starts)
# is fully suppressed after this time; a word must be shorter than it.
SPEECH_FILTER_NOISE_WINDOW_S = 1.5
# The minimum lies below the mean noise; this factor lifts it back up.
# Higher = more suppression, but quiet speech gets thinner. 1.0-2.0 scored
# equally on the 05.11. recordings; 2.0 keeps silence and chatter quietest.
SPEECH_FILTER_NOISE_FACTOR = 2.0
# Strongest attenuation of noise (0.3 = -10 dB). Lower values remove more,
# but leave gaps that make recognition worse (0.1 found 1 command, 0.3 found
# 3-4 of 18 at conf >= 0.7, raw audio none).
SPEECH_FILTER_FLOOR = 0.3
# A frame counts as speech above this SNR (dB) in the speech band, a block
# (0.25 s) above this share of speech frames.
SPEECH_FILTER_VOICE_SNR_DB = 6.0
SPEECH_FILTER_VOICED_SHARE = 0.2
# Automatic gain: the voice is brought to this level (dBFS), at most by this
# many dB; it rises by at most RELEASE dB per second, lowering is immediate.
SPEECH_FILTER_TARGET_DBFS = -20.0
SPEECH_FILTER_MAX_GAIN_DB = 24.0
SPEECH_FILTER_RELEASE_DB_S = 12.0
# Soft limiter above this share of full scale.
SPEECH_FILTER_LIMIT = 0.7

# Reply to a lone "Robi" (None = silent). It is only said after this pause
# (s): whoever says "Robi ... folge mir" with a short pause should not be
# interrupted by the "Ja?" -- while the robot is speaking, it does not
# listen.
SPEECH_WAKE_REPLY = "Ja?"
SPEECH_WAKE_REPLY_AFTER_S = 1.0

# Live feed from the microphone for the app (transcript and listen-in, both
# switchable in the app). The transcript shows this many recently heard
# sentences ...
SPEECH_LIVE_EVENTS = 15
# ... and for this long (s) after the last request the listening thread
# still computes level and partial text. If nobody is reading along, it
# costs nothing.
SPEECH_LIVE_HOLD_S = 3.0
# Listen-in: buffer this many blocks (0.25 s each) before some are dropped.
# Keep it small, otherwise you hear with a delay.
SPEECH_SOUND_BUFFER = 8

# Vosk models are trained on 16 kHz. If the microphone cannot do that, its
# own rate is used and Vosk resamples.
SPEECH_SAMPLE_RATE = 16000

# Wait time (s) before the next attempt when the microphone is gone.
SPEECH_RETRY_S = 3.0

# Failsafe after USB dropouts. After a crash the C270 came back faster than
# the USB microphone, and recognition then stayed stuck on the worse C270
# (which is why it is now excluded entirely). If it runs on a less
# preferred microphone, it checks this often (s) whether a better one has
# registered again, and switches ...
SPEECH_MICROPHONE_CHECK_S = 5.0
# ... if it was already there when opening and PortAudio still did not find
# it, it only tries again after this time (s) (no constant switching).
SPEECH_MICROPHONE_RETRY_S = 30.0
# If the microphone delivers only exact zeros for this long (s), the stream
# is dead (the device is gone without PortAudio reporting an error): reopen.
SPEECH_SILENT_S = 5.0
# If no block at all arrives for this long (s), the stream hangs: after a
# USB dropout, reading stopped forever without an error (level frozen,
# state "hoert", no more commands). Then reopen.
SPEECH_HANG_S = 3.0
# The listening thread buffers this many blocks (0.25 s each) when the
# evaluation briefly cannot keep up (cpu busy); older ones are
# dropped.
SPEECH_BLOCK_BUFFER = 20
# Closing a dead stream may take this long (s). If that hangs as well, it
# is abandoned so that the retry does not hang along with it.
SPEECH_CLOSE_S = 2.0
# If the listening thread itself makes no progress for this long (s) (e.g.
# even opening the microphone hangs in PortAudio), the watchdog starts a
# new one. Must be longer than a whole retry (deadline + closing + waiting).
SPEECH_THREAD_HANG_S = 15.0
# At most this many times in a row; after that state "fehler" with the hint
# to restart the server (every hanging thread is left behind).
SPEECH_THREAD_MAX_RESTARTS = 3
# During mapping the microphone is closed (no speech commands): the stream
# loads the USB bus that the lidar is also on, and Vosk loads the CPU that
# SLAM needs; a misheard "folgen" would also abort the mapping drive.
SPEECH_OFF_WHILE_MAPPING = True
# How often (s) the listening thread checks during the pause whether it is
# over.
SPEECH_PAUSE_CHECK_S = 0.5

# --- Health check / healthbot (health/) ---------------------------------------
#
# The robot drives to a person who is probably unwell, takes stock (posture,
# movement, answer, position on the floor), addresses them and gets help if
# there is no reaction. It never touches the person: nudging was removed on
# 09.12. (docs/decisions.md E19). Page: /healthbot.

# Main switch. Off: health_check is rejected.
HEALTH_ACTIVE = True

# Distance (m) back when the wheels spin against the person while closing
# in, and before it turns to look for a helper: pressed against a leg it had
# no room to turn and got stuck (fourth robot test 24.11.)
HEALTH_HELP_BACK_M = 0.3
# Wheels slipping: they turn, but the lidar does not see the scene ahead come
# closer. Blocked when the wheels gained at least HEALTH_SLIP_MIN_WAY_M within
# HEALTH_SLIP_WINDOW_S (s) while the median distance ahead (lidar points
# within ±HEALTH_SLIP_HALF_DEG, up to HEALTH_SLIP_MAX_RANGE_M, at least
# HEALTH_SLIP_MIN_POINTS of them) shrank by less than HEALTH_SLIP_RATIO of
# that way; windows turning more than HEALTH_SLIP_MAX_TURN_DEG do not count.
# Robot test: it drove into a leg and kept pushing, odometry counted 4 m.
HEALTH_SLIP_WINDOW_S = 1.0
HEALTH_SLIP_MIN_WAY_M = 0.05
HEALTH_SLIP_RATIO = 0.3
HEALTH_SLIP_HALF_DEG = 30.0
HEALTH_SLIP_MAX_RANGE_M = 6.0
HEALTH_SLIP_MIN_POINTS = 8
HEALTH_SLIP_MAX_TURN_DEG = 10.0
# closing in it slows down within this distance (m) of its goal, but never
# below the minimum (m/s): the motors do not start at very small values
HEALTH_APPROACH_SLOWDOWN_M = 0.6
HEALTH_APPROACH_MIN_SPEED = 0.07
# speed (m/s) of the healthbot's own drives (to the spot, viewpoints, home,
# helper search); the autonomous limit AUTONOMOUS_MAX_SPEED still applies
HEALTH_DRIVE_SPEED = 0.35
# search drives of the healthbot by map (viewpoints, helper search points)
# take a random reasonable route each time (ROUTE_VARIETY) instead of always
# the same shortest one. the drive to the reported spot, to the person,
# leading and home always take the shortest: random ones zig-zagged through
# chair rows on the alarm drive (robot test 10.12.2026). False: all shortest
HEALTH_RANDOM_ROUTE = True
# the healthbot stands still while it speaks: loud speech plus motor current
# tripped the usb overcurrent every time it talked while nudging or leading
# (robot log 09.12.2026), board, lidar and cameras then drop out. calls
# while chasing a helper now stop it for the sentence; False: talk and drive
HEALTH_QUIET_DRIVE = True
# pause (s) after braking before a sentence starts, the ramp needs this long
# to bring the wheels to a stop from the healthbot's speeds
HEALTH_QUIET_SETTLE_S = 0.4
# Highest turn rate (rad/s) for turning towards the person while closing in.
# Small, so the robot does not sweep sideways past them.
HEALTH_APPROACH_OMEGA_MAX = 0.3

# Approach: within this distance (m) of the goal it counts as arrived.
# Generous, because the reported spot is only approximate and the person
# lies there.
HEALTH_GOAL_TOLERANCE_M = 0.6
# If something is in the way and the goal is closer than this (m), that is
# enough: the obstacle is then usually the person.
HEALTH_BLOCKED_ENOUGH_M = 1.2
# map drives of the healthbot: a goal in or behind a wall (reported spot,
# search point) moves up to this far (m) to the nearest drivable spot, also
# across the wall; NAV_GOAL_SNAP_M only searches through free space
HEALTH_GOAL_SNAP_M = 1.5
# The reported spot is where the person lies, so the drive there ends
# HEALTH_SPOT_STANDOFF_M (m) before it, or as soon as someone lying in its
# area is seen over HEALTH_SPOT_CONFIRM_FRAMES frames within
# HEALTH_SPOT_WATCH_M (m) of it. Robot test: the spot lay just behind the
# person, it drove round them and into their legs.
HEALTH_SPOT_STANDOFF_M = 1.2
HEALTH_SPOT_WATCH_M = 2.5
HEALTH_SPOT_CONFIRM_FRAMES = 3

# Overall picture: observe this long (s) how much the person moves.
HEALTH_OBSERVE_S = 5.0
# the same distance to the person every time: farther than HEALTH_CLOSE_MAX_M
# (m) it drives up to HEALTH_CLOSE_TARGET_M, nearer than HEALTH_CLOSE_MIN_M it
# backs off to it, keeping them centred, at most HEALTH_CLOSE_MAX_S (s).
# robot test 09.12.: it stayed far away and spoke from there; presentation
# feedback 10.12.: sometimes 5 m, sometimes 10 cm, wanted is about 1 m
HEALTH_CLOSE_MAX_M = 1.3
HEALTH_CLOSE_TARGET_M = 1.0
HEALTH_CLOSE_MIN_M = 0.7
HEALTH_CLOSE_MAX_S = 20.0
HEALTH_CLOSE_SPEED = 0.2
HEALTH_CLOSE_BACK_SPEED = 0.12
# a person found farther than this (m) is first approached by map along a
# planned route to about HEALTH_CLOSE_TARGET_M from them, then looked for again
# (at most HEALTH_CLOSE_PLAN_SEARCH_S, s) before the last bit; straight at them
# it drove into chair rows (robot test 10.12.2026). nearer, or without a map,
# it closes in straight; 0 switches it off
HEALTH_CLOSE_PLAN_M = 2.0
HEALTH_CLOSE_PLAN_SEARCH_S = 8.0
# distance from the depth camera first, it measures the person itself; without
# a fresh image the smaller of lidar and image size (the lidar passes over
# someone lying). the band in the person's direction: this share of the box
# width, at least HEALTH_DEPTH_MIN_HALF_DEG either side; points lower than
# HEALTH_DEPTH_MIN_HEIGHT_M (m) count as floor; at least HEALTH_DEPTH_MIN_POINTS
# points, of which the HEALTH_DEPTH_PERCENTILE percentile (the near part is the
# person, the far part the wall behind)
HEALTH_DEPTH_BOX_SHARE = 0.6
HEALTH_DEPTH_MIN_HALF_DEG = 2.0
HEALTH_DEPTH_MIN_HEIGHT_M = 0.08
HEALTH_DEPTH_MIN_POINTS = 30
HEALTH_DEPTH_PERCENTILE = 25.0
# turns on the spot first while the person is further off centre (degrees)
HEALTH_CLOSE_TURN_FIRST_DEG = 15.0
# body sizes (m) for the distance from the image: standing height, sitting
# height, and the longest side of someone lying or slumped
HEALTH_SIZE_STANDING_M = 1.7
HEALTH_SIZE_SITTING_M = 1.2
HEALTH_SIZE_LYING_M = 1.5
# If the keypoints move less than this on average (pixels, 640 image), the
# person counts as motionless. Holds for a person whose box diagonal is
# HEALTH_MOTIONLESS_REF_DIAG_PX; for smaller/larger people the threshold
# scales along (factor 0.5..2), since jitter and movement shrink with the
# distance. 0 for the reference switches the scaling off.
HEALTH_MOTIONLESS_PX = 10.0
HEALTH_MOTIONLESS_REF_DIAG_PX = 300.0
# Keypoints for the motion measure need at least this confidence (higher than
# POSE_KP_MIN_CONF): unsure points jump around and looked like movement.
# Robot test 01.12.: a person lying still counted as moving (6 px threshold,
# RMS over single points).
HEALTH_MOTION_KP_MIN_CONF = 0.5
# Sitting or standing still is not motionless: with the torso at least this
# steep (degrees from horizontal) and the head above the shoulders the person
# counts as upright, and a quiet upright person is no warning sign (someone
# working at a desk barely moves). Flatter torso or hanging head: slumped.
HEALTH_UPRIGHT_DEG = 60.0
# Upright with the thighs flatter than this (degrees from horizontal): sitting,
# otherwise standing.
HEALTH_SIT_THIGH_DEG = 45.0
# Lying: shoulder-hip axis flatter than this many degrees from horizontal.
HEALTH_LYING_DEG = 35.0
# ... or the box is this much wider than tall (fallback without keypoints).
HEALTH_LYING_ASPECT = 1.3
# ... or lying lengthwise to the camera, where the torso looks upright: the
# torso (shoulders to hips) appears shorter than this share of the shoulder
# width (standing: ~1.2-2.5). Hips above the shoulders count too.
HEALTH_FORESHORTEN_RATIO = 0.45
# Over several frames lying counts when at least this share of the frames
# says so (the observation and the watch).
HEALTH_LYING_SHARE = 0.6
# On the floor: lidar echo at the person's angle, but low -- the lidar
# measures at ~17 cm height. A lying body gives a wide piece there at least
# this long (m).
HEALTH_FLOOR_MIN_WIDTH_M = 0.35
# Without lidar echo: if the person's lower edge is below this share of the
# image height, they probably lie on the floor (the camera looks slightly down).
HEALTH_FLOOR_IMAGE_BOTTOM = 0.75
# Searching: turn this fast (rad/s) until it sees a person ...
HEALTH_SEARCH_OMEGA = 0.5
# ... someone in the image who does not count yet (one frame says sitting,
# or not sure where they are): first hold still this long (s), since the pose
# model sees better without motion blur, then turn on at this share of the
# speed. Robot test 01.12.: it swept past the person at full speed and kept
# turning in circles.
HEALTH_SUSPECT_HOLD_S = 1.0
HEALTH_SUSPECT_OMEGA_FACTOR = 0.35
# at most this long (s) per search slow or holding, so a flickering detection
# or someone who never counts does not eat the whole search time
HEALTH_SUSPECT_MAX_S = 6.0
# ... at most this long (s), about one turn.
HEALTH_SEARCH_S = 18.0
# A person counts as centred when less than this many degrees off.
HEALTH_CENTERED_DEG = 8.0
# check at a point on the map (/map, "Person prüfen"): only a person whose
# lidar position lies within this radius (m) of the point counts, so
# someone standing elsewhere in the room is not checked by mistake
HEALTH_AREA_RADIUS_M = 1.5
# area search: if nobody lying is seen from where it arrived (person behind
# a table, a chair, a sofa), it drives to points on a circle around the spot
# and looks again from there; radius (m), number of points at most, how far
# apart on the circle (degrees) and how long it looks at each point (s)
HEALTH_VIEWPOINT_RADIUS_M = 1.2
HEALTH_VIEWPOINT_MAX = 4
HEALTH_VIEWPOINT_STEP_DEG = 70.0
HEALTH_VIEWPOINT_SEARCH_S = 8.0
# a viewpoint needs this much room (m) to the nearest wall on the map
HEALTH_VIEWPOINT_CLEARANCE_M = 0.3
# before speaking it turns until the face is centred, so the camera (tilt
# servo for the height) looks the person in the eye; at most this long (s)
HEALTH_FACE_S = 4.0

# Wait this long (s) for an answer after asking.
HEALTH_ANSWER_S = 7.0
# Questions and announcements (voice; spoken German).
HEALTH_QUESTION = "Hallo, hören Sie mich? Geht es Ihnen gut?"
HEALTH_QUESTION_HELP = "Brauchst du Hilfe?"
HEALTH_ANNOUNCE_HELP = "Achtung! Hier liegt eine Person und reagiert nicht. Ich hole Hilfe."
HEALTH_ANNOUNCE_OK = "Gut, dass es dir gut geht. Ich fahre zurück."
# Words that count as an answer (German speech). "ja"/"hilfe" means: get help.
HEALTH_WORDS_HELP = ("ja", "hilfe", "hilf mir")
HEALTH_WORDS_NO = ("nein", "alles gut", "geht schon")
# answers to the first question "geht es ihnen gut?": here "ja" means well
# and "nein" means unwell; unwell words win, "nicht gut" counts as unwell
HEALTH_WORDS_WELL = ("ja", "gut", "alles gut", "mir geht es gut", "geht schon", "okay", "passt",
                     "alles okay")
# other words that show the person answers (without saying how they are);
# anything else heard counts as no answer: the microphone picks up scraps
# of talk nearby
HEALTH_WORDS_RESPONSE = ("hallo", "was ist los", "wer bist du", "lass mich", "geh weg")
HEALTH_WORDS_UNWELL = ("nein", "hilfe", "hilf mir", "schlecht", "schmerzen", "weh", "nicht gut",
                       "tut weh")
# speaker or microphone just dropped out (usb reset): wait at most this long
# (s) for it to come back before the question goes unheard
HEALTH_AUDIO_WAIT_S = 6.0
# drive connection lost during a check: the check pauses and goes on when the
# drive is back within this time (s), otherwise it is cancelled
HEALTH_DRIVE_RECONNECT_S = 30.0
# a usb hub reset takes lidar, cameras and audio along, and they come back
# later than the board: after the reconnect the check stays paused until
# lidar, pose frames and (driving by map) the map position are back, at most
# this long (s), then goes on with what there is
HEALTH_RECOVER_S = 45.0
# pose detection counts as back when its last frame is at most this old (s)
HEALTH_RECOVER_POSE_AGE_S = 2.0
# once a person needs help the check is never cancelled for a lost drive:
# after HEALTH_DRIVE_RECONNECT_S it calls with music and keeps waiting, up to
# this long (s) in total, and goes on fetching help when the drive is back
HEALTH_HELP_DRIVE_WAIT_S = 600.0

# fetching help: after the alarm it looks for an upright person (not the one
# lying there) in the mapped area, asks them to follow and leads them to the
# person on the floor. off: drive home and play music, as before
HEALTH_FETCH_HELP = True
# a helper must be at least this far (m) from the person on the floor
HEALTH_HELPER_MIN_FROM_VICTIM_M = 1.5
# nobody whose line of sight passes this close (m) to the person on the
# floor counts as a helper: the lidar measures past someone lying and the
# camera may take them for upright (robot test: the victim was the helper)
HEALTH_HELPER_SIGHT_M = 1.0
# a helper must look upright (sitting, standing) in this many frames in a row
HEALTH_HELPER_CONFIRM_FRAMES = 3
# once it drives to a helper, only this many frames in a row of them lying
# give them up; walking away seen from behind the posture is often unclear,
# and their way may lead past the person (robot test 07.12.: dropped twice
# while still in view)
HEALTH_HELPER_DROP_FRAMES = 5
# search points at least this far (m) from the person on the floor: it first
# drives away from them, out of the room. anyone in the same room would have
# noticed the person already, so looking around there wastes time. a map
# without points that far (a single room) falls back to the second distance
HEALTH_HELPER_POINT_MIN_FROM_VICTIM_M = 5.0
HEALTH_HELPER_POINT_FALLBACK_M = 2.5
# driving up to a helper: at most this long (s); the drive guard holding for
# HEALTH_HELPER_HOLD_S counts as there
HEALTH_HELPER_APPROACH_S = 30.0
HEALTH_HELPER_HOLD_S = 1.5
# search for a helper at most this long (s) in total
HEALTH_HELPER_SEARCH_S = 180.0
# search points across the map: spacing (m), room to walls (m), how many at
# most. far apart: it watches for people while driving between them, and with
# 1.5 m it spent the whole search time turning at the first few points
HEALTH_HELPER_POINT_SPACING_M = 5.0
# each grid cell takes its freest spot (room middle), counting unknown map
# areas as walls: with 0.35 m and cell centres it drove almost into the wall
# before turning (robot test 07.12.). narrow places fall back to the second value
HEALTH_HELPER_POINT_CLEARANCE_M = 1.0
HEALTH_HELPER_POINT_MIN_CLEARANCE_M = 0.6
HEALTH_HELPER_POINTS_MAX = 12
# path lengths between search points are counted on a grid of this size (m):
# the tour goes around walls, not through them; coarse enough to stay fast on
# the pi, fine enough for a doorway
HEALTH_HELPER_PATH_STEP_M = 0.2
# at each search point it turns this long (s), about one round
HEALTH_HELPER_LOOK_S = 14.0
# it drives up to this distance (m) to a helper before talking to them
HEALTH_HELPER_TALK_M = 1.0
# a helper out of sight this long (s) is given up (it turns towards where
# they were last seen meanwhile)
HEALTH_HELPER_LOST_S = 4.0
# walking away: the helper is this much (m) further than the nearest it has
# been. then it follows at HEALTH_HELPER_CHASE_SPEED (m/s), calls one of
# HEALTH_HELPER_STOP_CALLS every HEALTH_HELPER_STOP_CALL_S (s) and gives up
# after HEALTH_HELPER_CHASE_S (s)
HEALTH_HELPER_AWAY_M = 0.3
HEALTH_HELPER_CHASE_SPEED = 0.35
# helper drops out of the pose detection for a moment (walking, turned away):
# roll on with the last command for this long (s), fading out, instead of a
# hard stop and restart every frame -- that stop/go reset the usb hub and the
# board was gone (robot test 09.12., like FOLLOW_HOLD_S for following)
HEALTH_HELPER_COAST_S = 0.5
HEALTH_HELPER_STOP_CALL_S = 5.0
HEALTH_HELPER_CHASE_S = 60.0
# leading: speed (m/s); someone counts as following when the lidar sees
# something within this distance (m) and half angle (degrees) behind the robot
# (in front while it reverses, HEALTH_LEAD_REVERSE)
HEALTH_LEAD_SPEED = 0.25
HEALTH_FOLLOW_MAX_M = 1.6
HEALTH_FOLLOW_HALF_DEG = 30.0
# nobody behind for this long (s): stop, call and wait at most HEALTH_LEAD_WAIT_S,
# at most HEALTH_LEAD_TRIES times, then it goes on alone
HEALTH_FOLLOW_LOST_S = 3.0
HEALTH_LEAD_WAIT_S = 10.0
HEALTH_LEAD_TRIES = 3
# leading by map it reverses to the person along the planned route: the front
# lidar and the camera keep the helper in view (driving forward it lost them,
# robot test 10.12.2026). it stops HEALTH_LEAD_STOP_M (m) from the person:
# nothing looks down behind the robot and the lidar passes over someone lying.
# without a map it drives forward. False: always forward
HEALTH_LEAD_REVERSE = True
HEALTH_LEAD_STOP_M = 1.2
# reversing, an upright person this close (m) in the camera also counts as following
HEALTH_FOLLOW_CAMERA_M = 2.5
HEALTH_HELPER_CALL = ("Entschuldigung! Dort liegt eine Person und braucht Hilfe. "
                      "Bitte folgen Sie mir.")
HEALTH_HELPER_WAIT_CALL = "Bitte folgen Sie mir!"
# said while leading when the drive is back after a dropout
HEALTH_HELPER_RESUME_CALL = "Es geht weiter. Bitte folgen Sie mir!"
# called out at once when it spots a helper (also while driving), so they
# notice the robot before it reaches them
HEALTH_HELPER_HAIL = "Hallo! Bitte warten Sie, ich brauche Ihre Hilfe!"
HEALTH_HELPER_STOP_CALLS = (
    "Bitte bleiben Sie stehen!",
    "Hallo, warten Sie bitte! Jemand braucht Hilfe!",
    "Bitte warten Sie, ein Notfall!",
)
HEALTH_HELPER_ARRIVED = "Hier liegt die Person. Bitte helfen Sie ihr."
HEALTH_HELPER_NONE = "Ich finde niemanden. Ich rufe weiter um Hilfe."
# Called out at the start of every further search round; the search repeats
# its points until HEALTH_HELPER_SEARCH_S is up (robot test: one round of 18 s)
HEALTH_HELPER_ROUND_CALL = "Hallo! Ist hier jemand? Hier braucht jemand Hilfe!"

# Detect on its own: if pose detection sees a lying person continuously
# for this long (s), it starts the check by itself.
HEALTH_AUTO_DETECT = True
HEALTH_AUTO_S = 3.0
# A lying person lost for at most this long (s) does not restart the wait:
# the pose detection misses a frame now and then.
HEALTH_AUTO_GAP_S = 1.0

# the live view on /healthbot keeps the pose detection on while it asks; without a request
# for this long (s) it goes off again so the Hailo is free
CONDITION_VIEW_LEASE_S = 5.0
# vote and motion on the page over the last this many seconds (s); the
# healthbot itself votes over its whole look
CONDITION_VIEW_HISTORY_S = 3.0
# last pose model comparison from scripts/bench_pose.py, shown on the page
CONDITION_BENCHMARK_FILE = Path.home() / ".rosmaster" / "pose_benchmark.json"

# Music when getting help (in the package under data/).
HEALTH_MUSIC_FILE = "BeatboxJungs.m4a"
HEALTH_MUSIC_TITLE = "Beatbox Jungs"

# --- Link to the wifi CSI fall detection (health/fall_link.py) ---------------

# address of the fall detection pi, e.g. "http://10.42.0.80:8080"; None = off
# (with --mock simulated); changed at runtime via POST /sturz/einstellungen and
# then kept with the room in FALL_LINK_STATE_PATH
FALL_LINK_URL: str | None = None
FALL_LINK_STATE_PATH = Path.home() / ".rosmaster" / "sturz.json"
# the detector updates about 5 times a second and latches an alarm for a while,
# so polling twice a second misses nothing
FALL_LINK_POLL_S = 0.5
# a lost detector must not hold up the loop for long
FALL_LINK_TIMEOUT_S = 1.5
# confidence curve shown in the presentation (s)
FALL_LINK_HISTORY_S = 60.0
# last alarms kept with what the robot did
FALL_LINK_EVENTS = 10
# name sent with the acknowledgement
FALL_LINK_BY = "rosmaster-x3"
# simulation: how long a test fall stays latched (s)
FALL_LINK_SIM_LATCH_S = 20.0
# simulation: alarm threshold shown, and the person switches between walking
# and resting this often (s)
FALL_LINK_SIM_THRESHOLD = 0.6
FALL_LINK_SIM_PERIOD_S = 8.0
# confidence sent with a test fall (the detector alarms above its threshold)
FALL_LINK_TEST_CONFIDENCE = 0.93
# a fall whose check could not start (healthbot busy, pose unknown) is tried
# again this often (s) while the detector still reports it
FALL_LINK_RETRY_S = 3.0
# room names longer than this are cut (they show on the slide)
FALL_LINK_ROOM_NAME_MAX = 40
# alarm ids remembered as handled; old ones drop out
FALL_LINK_SEEN_MAX = 100
