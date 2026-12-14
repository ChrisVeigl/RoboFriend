"""
Log file of the robot link: what happened before the robot restarted?

One file per day, logs/robot_YYYYMMDD.jsonl, one JSON object per line:

    {"time": "2026-12-14 21:35:10.639", "kind": ..., ...}

kind
    connect        fw, boot, address, restarted (the robot started again since the last connection)
    restart        the robot restarted: silent_s (since its last message) and its last status
    disconnect     silent_s, last status
    event          data: the robot's console line (also "reset", "before_reset" and "crash" of its start)
    status         data: the complete status message with memory ("mem") and diagnosis ("diag") figures,
                   once a second while the robot does something, every 10 s when idle

Every line is written to the disk at once. A problem with the file never disturbs the link.
"""

import json
import os
import time

ACTIVE_SECONDS = 1.0
IDLE_SECONDS = 10.0


class RobotLog:

    def __init__(self, folder):

        self.folder = folder
        self._day = None
        self._out = None
        self._last_status = 0.0
        self._last_state = None
        self._failed = False

    @property
    def path(self):
        return os.path.join(self.folder, f"robot_{self._day}.jsonl") if self._day else None

    def write(self, kind, **data):

        now = time.time()
        local = time.localtime(now)
        day = time.strftime("%Y%m%d", local)

        try:
            if self._out is None or day != self._day:
                self.close()
                os.makedirs(self.folder, exist_ok=True)
                self._day = day
                self._out = open(self.path, "a", encoding="utf-8")
            stamp = time.strftime("%Y-%m-%d %H:%M:%S", local) + f".{int(now * 1000) % 1000:03d}"
            self._out.write(json.dumps({"time": stamp, "kind": kind, **data}, separators=(",", ":"),
                                       ensure_ascii=False) + "\n")
            self._out.flush()
            self._failed = False
        except (OSError, ValueError, TypeError) as error:
            if not self._failed:                     # say it once, not ten times a second
                self._failed = True
                print("[ROBOT] cannot write the robot log:", error)

    def status(self, msg):
        """A status message: written once a second while the robot is busy, seldom when idle, always on a new state."""

        now = time.monotonic()
        state = msg.get("s")
        wait = IDLE_SECONDS if state == "IDLE" else ACTIVE_SECONDS

        if state == self._last_state and now - self._last_status < wait:
            return

        self._last_status = now
        self._last_state = state
        self.write("status", data=msg)

    def close(self):

        if self._out is not None:
            try:
                self._out.close()
            except OSError:
                pass
            self._out = None
