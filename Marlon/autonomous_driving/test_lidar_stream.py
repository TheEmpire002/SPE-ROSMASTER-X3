"""Checks the bulk lidar reader (sensors/lidar.py) -- without the robot.

    python Marlon/autonomous_driving/test_lidar_stream.py

The rplidar library read every measurement on its own and fell behind the
stream by about 1 %; every ~30 s its buffer limit restarted the scan and the
robot was blind for ~2 s. The bulk reader parses the bytes itself and skips
ahead to the newest revolution. Checked here with synthetic packets in the
RPLIDAR standard scan format: parsing, resync after garbage, skipping old
revolutions, fragments, the timeout and the frame conversion.
"""

import math
import pathlib
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "robot" / "src"))

from rosmaster_assist import config  # noqa: E402
from rosmaster_assist.sensors import lidar as ld  # noqa: E402

error = 0


def check(name, condition, info=""):
    global error
    print(("OK    " if condition else "FEHLER"), name, info)
    error += not condition


def packet(angle_deg, dist_mm, start=False, quality=15):
    """One measurement as the A1 sends it."""
    s = 1 if start else 0
    b0 = (quality << 2) | ((1 - s) << 1) | s
    a = int(round(angle_deg * 64))
    d = int(round(dist_mm * 4))
    return bytes([b0, ((a << 1) & 0xFF) | 1, (a >> 7) & 0xFF, d & 0xFF, (d >> 8) & 0xFF])


def revolution(points=200, dist_mm=1500.0, offset_deg=0.0):
    return b"".join(packet((offset_deg + i * 360.0 / points) % 360.0, dist_mm, start=(i == 0))
                    for i in range(points))


class FakeSerial:
    """in_waiting and read() like pyserial over a fixed byte stream; a read
    asking for more than is left returns what is there (the timeout)."""

    def __init__(self, data=b""):
        self.data = bytearray(data)

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, n):
        out = bytes(self.data[:n])
        del self.data[:n]
        return out


def reader(data):
    r = ld.RPLidar(port="/dev/none")
    r._serial = FakeSerial(data)
    r._parser = ld.StreamParser()
    return r


# --- parser ---
p = ld.StreamParser(min_points=60)
check("first revolution unfinished: nothing yet", p.feed(revolution(200)) == [])
done = p.feed(revolution(200, dist_mm=2000.0))
check("next start flag completes the revolution", len(done) == 1 and len(done[0]) == 200, len(done))
first = done[0]
check("angle and distance decoded", abs(first[0][0]) < 0.02 and abs(first[0][1] - 1500.0) < 0.3
      and abs(first[50][0] - 90.0) < 0.02, first[:1] + first[50:51])

# split anywhere: the leftover bytes wait for the rest of the packet
p = ld.StreamParser(min_points=60)
stream = revolution(150) + revolution(150) + packet(0.0, 1000.0, start=True)
got = []
for i in range(0, len(stream), 7):
    got += p.feed(stream[i:i + 7])
check("split into 7-byte pieces: same revolutions", len(got) == 2 and all(len(g) == 150 for g in got), len(got))

# bytes lost in the middle (dropout, partial read): it falls into step again
p = ld.StreamParser(min_points=60)
first = revolution(200)
noisy = first[:502] + first[505:] + revolution(200) + packet(0.0, 1000.0, start=True)
got = p.feed(noisy)
check("resync after lost bytes", len(got) == 2 and len(got[1]) == 200 and 190 <= len(got[0]) < 200
      and p.skipped_bytes > 0, (len(got), len(got[0]), p.skipped_bytes))

# zero distance (no echo) is no point, fragments are no revolution
p = ld.StreamParser(min_points=60)
holes = b"".join(packet(i * 1.8, 0.0 if i % 2 else 1200.0, start=(i == 0)) for i in range(200))
got = p.feed(holes + revolution(30) + revolution(100))
check("no echo: point left out", len(got[0]) == 100, len(got[0]))
check("fragment below LIDAR_MIN_SCAN_POINTS: dropped", len(got) == 1, len(got))

# no start flag ever: the collection does not grow without limit
p = ld.StreamParser(min_points=60)
p.feed(packet(0.0, 1000.0, start=True) + b"".join(packet(1.0, 1000.0) for _ in range(ld._MAX_SCAN_PACKETS + 10)))
check("lost start flag: collection reset", p.since_start == 0 and p._current is None)

# parsing must keep up with the stream easily (10 kB/s)
p = ld.StreamParser()
data = revolution(400) * 25
t0 = time.perf_counter()
p.feed(data)
dt = time.perf_counter() - t0
check("parses 10 000 measurements in well under a second", dt < 0.3, f"{dt * 1000:.0f} ms")

# --- reader ---
r = reader(revolution(200) + revolution(200) + revolution(200, dist_mm=3000.0) + packet(0.0, 900.0, start=True))
scan = r.read()
check("several revolutions waiting: the newest one", scan is not None
      and abs(sum(scan.ranges) / len(scan.ranges) - 3.0) < 0.01, None if scan is None else round(scan.ranges[0], 2))
check("older revolutions counted as skipped", r.skipped == 2, r.skipped)

# angle convention: the driver counts clockwise, the robot counter-clockwise
deg = 30.0
r = reader(b"".join(packet(deg if i == 0 else 180.0 + i * 0.5, 1000.0, start=(i == 0)) for i in range(100))
           + packet(0.0, 1000.0, start=True))
scan = r.read()
expected = (-deg + config.LIDAR_ANGLE_OFFSET_DEG) % 360.0
check("frame conversion as before", scan is not None and abs(scan.angle[0] - expected) < 0.05,
      None if scan is None else round(scan.angle[0], 2))

# out of range points are dropped
r = reader(b"".join(packet(i, 50.0 if i < 10 else 1000.0, start=(i == 0)) for i in range(100))
           + packet(0.0, 1000.0, start=True))
scan = r.read()
check("points nearer than LIDAR_MIN_M dropped", scan is not None and len(scan.ranges) == 90)

# trailing packets after the end: the timestamp moves back
r = reader(revolution(200) + revolution(200) + b"".join(packet(i, 1000.0, start=(i == 0)) for i in range(100)))
before = time.monotonic()
scan = r.read()
lag = before - scan.timestamp
check("timestamp: half a revolution after the end means half a revolution old",
      abs(lag - 0.5 * ld.Scan.DEFAULT_DURATION_S) < 0.02, round(lag, 3))

# the lidar stops sending: an error, so the service reconnects
r = reader(revolution(200)[:300])
try:
    r.read()
    check("silent lidar: raises", False)
except RuntimeError as exc:
    check("silent lidar: raises", "Lidar" in str(exc), str(exc))

# without bulk reading the library path still works
r = ld.RPLidar(port="/dev/none")
r._scans = iter([[(15, 90.0, 1000.0), (15, 180.0, 2000.0)]])
scan = r.read()
check("library reader still converts", scan is not None and len(scan.ranges) == 2
      and math.isclose(scan.ranges[1], 2.0))

print()
print("all passed" if error == 0 else f"{error} errors")
sys.exit(1 if error else 0)
