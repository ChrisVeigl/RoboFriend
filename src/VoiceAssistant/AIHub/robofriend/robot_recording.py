"""
Recordings of the robot's distance sensor (ToF, 8x8 zones) during a drive.

With "tofrec on" the robot sends one binary frame per sensor frame (15 per
second). They are written to a file and can be laid over the floor plan,
to see what the sensor really delivers along walls and through doors.

Frame, 478 bytes, little endian (468 from firmware before 0.8.2: without the last part):
    "TOFR", uint32 ms, int32 x mm, int32 y mm, int16 heading (0.01 deg),
    uint8 state, uint8 flags (bit 0: floor fitted), then 64 zones
    (row * 8 + column): uint8 status (5 = valid), int16 x, y, z in mm =
    the point in the robot frame (x forward from the axle centre, y left,
    z above the floor); 0 0 0 without a distance;
    then the uncorrected odometry: int32 x mm, int32 y mm, int16 heading
    (0.01 deg), in a frame of its own. With it other settings of the
    correction at the guide walls can be tried out on the same drive.
From firmware 0.9.0 the side sensors send the same frame with the tag
"TOFS" (right) or "TOFL" (left, from 0.9.1); their points are also in the
robot frame; flags 0.

File (JSON lines): a header line
    {"type": "tofrec", "version": 1, "started": ..., "robot": ..., ...}
(padded with spaces: "side" is filled in when the robot confirms the recording, from firmware 0.9.3:
    "side": {"right": {"yaw_deg": -90.2, "yawcal": 1, "yaw_sig_deg": 0.3}, ...}
the side sensors' yaw, whether it was calibrated (yawcal) and how well; yaw_sig_deg -1 if not)
then one line per frame
    {"t": ms, "x": mm, "y": mm, "th": deg, "s": state, "f": floor fitted,
     "r": [x, y, th] (uncorrected odometry, from firmware 0.8.2),
     "z": [[zone, status, x, y, z], ...]}      (zones with a distance only)
and "k": "right" / "left" in the frames of the side sensors (none: forward).
The pose is in the homebase frame, like everything the robot reports.

No GUI code here; used by robot_link.py, robot_tab.py and robot_sim.py.
"""

import json
import math
import os
import struct
import time

TAG = b"TOFR"
SIDE_TAGS = {b"TOFS": "right", b"TOFL": "left"}    # the side sensors (firmware 0.9.0 / 0.9.1)
HEAD_BYTES = 20
OLD_FRAME_BYTES = HEAD_BYTES + 64 * 7        # firmware before 0.8.2
FRAME_BYTES = OLD_FRAME_BYTES + 10
STATES = ("IDLE", "TEACH", "FOLLOW", "ALIGN", "OVERRIDE", "SCAN", "CAL", "MANUAL")
VALID = 5                        # zone status of a good measurement

CELL_MM = 30                     # the points are collected in cells of this size
LOW_Z_MM = 40                    # below: the floor
WALL_Z_MM = 100                  # from here on a point counts as wall or furniture, below as a low object
MAX_RANGE_MM = 3500


def parse_frame(data):
    """Binary frame -> {"t", "x", "y", "th", "s", "f", "z": [[zone, status, x, y, z], ...]} or None.
    A frame of a side sensor also has "k": "right" or "left"."""

    if len(data) not in (FRAME_BYTES, OLD_FRAME_BYTES) or (data[:4] != TAG and data[:4] not in SIDE_TAGS):
        return None

    ms, x, y, th, state, flags = struct.unpack_from("<IiihBB", data, 4)
    zones = []
    for i in range(64):
        status, zx, zy, zz = struct.unpack_from("<Bhhh", data, HEAD_BYTES + i * 7)
        if zx or zy or zz:
            zones.append([i, status, zx, zy, zz])

    frame = {"t": ms, "x": x, "y": y, "th": th / 100.0,
             "s": STATES[state] if state < len(STATES) else str(state), "f": flags & 1}
    if len(data) == FRAME_BYTES:
        rx, ry, rth = struct.unpack_from("<iih", data, OLD_FRAME_BYTES)
        frame["r"] = [rx, ry, rth / 100.0]
    frame["z"] = zones
    if data[:4] in SIDE_TAGS:
        frame["k"] = SIDE_TAGS[data[:4]]

    return frame


def pack_frame(ms, x, y, th_deg, state, fitted, zones, raw=None, side=None):
    """The opposite of parse_frame (for the simulated robot). zones: {zone: (status, x, y, z)}, raw: odometry,
    side: "right" or "left" for a frame of a side sensor."""

    data = bytearray(FRAME_BYTES)
    data[:4] = {v: k for k, v in SIDE_TAGS.items()}[side] if side else TAG
    struct.pack_into("<IiihBB", data, 4, int(ms) & 0xFFFFFFFF, int(round(x)), int(round(y)),
                     int(round(th_deg * 100)), STATES.index(state) if state in STATES else 0, 1 if fitted else 0)
    for i in range(64):
        status, zx, zy, zz = zones.get(i, (255, 0, 0, 0))
        struct.pack_into("<Bhhh", data, HEAD_BYTES + i * 7, status,
                         *(max(-32768, min(32767, int(round(v)))) for v in (zx, zy, zz)))
    rx, ry, rth = raw or (x, y, th_deg)
    struct.pack_into("<iih", data, OLD_FRAME_BYTES, int(round(rx)), int(round(ry)), int(round(rth * 100)))

    return bytes(data)


class Recording:
    """What is drawn on the map: the cells in which something was seen, and where the robot drove."""

    def __init__(self):
        self.frames = 0
        self.cells = {}              # (ix, iy) in CELL_MM steps, homebase frame -> 1 = wall height, 0 = low object
        self.track = []              # [(x, y)] mm, homebase frame
        self.file = None
        self.meta = {}
        self.started = time.time()
        self.seconds = 0.0           # robot time between the first and the last frame
        self._t0 = None

    def add(self, frame):

        self.frames += 1
        if self._t0 is None:
            self._t0 = frame["t"]
        self.seconds = ((frame["t"] - self._t0) & 0xFFFFFFFF) / 1000.0

        x, y = frame["x"], frame["y"]
        if not frame.get("k") and (not self.track or math.hypot(x - self.track[-1][0], y - self.track[-1][1]) >= 20):
            self.track.append((x, y))

        th = math.radians(frame["th"])
        c, s = math.cos(th), math.sin(th)

        for _, status, zx, zy, zz in frame["z"]:
            if status != VALID or zz < LOW_Z_MM or math.hypot(zx, zy) > MAX_RANGE_MM:
                continue
            key = (int((x + c * zx - s * zy) // CELL_MM), int((y + s * zx + c * zy) // CELL_MM))
            kind = 1 if zz >= WALL_Z_MM else 0
            if self.cells.get(key, -1) < kind:
                self.cells[key] = kind

    def summary(self):
        return f"{self.frames} sensor frames in {self.seconds:.0f} s, {len(self.cells)} cells with points"


HEADER_BYTES = 1024             # the header line is padded to this: things the robot reports later fit in


class Recorder(Recording):
    """A recording that is also written to a file."""

    def __init__(self, folder, meta):

        super().__init__()
        os.makedirs(folder, exist_ok=True)
        self.file = os.path.join(folder, time.strftime("tof_%Y%m%d_%H%M%S.jsonl"))
        self.meta = dict(meta, type="tofrec", version=1, started=time.strftime("%Y-%m-%d %H:%M:%S"))
        self._out = open(self.file, "wb")
        self._out.write(self._header())

    def _header(self):
        text = json.dumps(self.meta, separators=(",", ":")).encode("utf-8")
        return text + b" " * max(0, HEADER_BYTES - 1 - len(text)) + b"\n"

    def update_meta(self, **values):
        """Add to the header line (in place, while it fits). Returns True if it was written."""

        old = dict(self.meta)
        self.meta.update(values)
        line = self._header()
        if self._out is None or len(line) > HEADER_BYTES:
            self.meta = old
            return False
        end = self._out.tell()
        self._out.seek(0)
        self._out.write(line)
        self._out.seek(end)
        return True

    @property
    def open(self):
        return self._out is not None

    def add(self, frame):

        super().add(frame)
        if self._out is not None:
            self._out.write((json.dumps(frame, separators=(",", ":")) + "\n").encode("utf-8"))

    def close(self):

        if self._out is not None:
            self._out.close()
            self._out = None


def load(path):
    """Recording file -> Recording (with .meta and .file). Raises ValueError if it is not one."""

    rec = Recording()
    rec.file = path

    with open(path, encoding="utf-8") as f:
        try:
            rec.meta = json.loads(f.readline())
        except ValueError:
            rec.meta = None
        if not isinstance(rec.meta, dict) or rec.meta.get("type") != "tofrec":
            raise ValueError("not a sensor recording")
        for line in f:
            try:
                frame = json.loads(line)
                rec.add(frame)
            except (ValueError, KeyError, TypeError):
                continue                 # a line cut off at the end of the file

    return rec
