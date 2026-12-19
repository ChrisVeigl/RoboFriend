"""
Link to the PathFollower robot.

The robot connects to the assistant's WebSocket server (remote_audio.py)
with the role "robot". This module keeps what the robot reports and sends
it commands. It is used by the Robot tab of the window and by the robot
skill; all methods can be called from any thread.

Protocol (JSON text frames with a "type", see ../PathFollower/README.md)
-----------------------------------------------------------------------
robot -> hub
  hello      role, name, token, fw, boot (random per robot start), limits {nodes, edges, verts, name,
             route_pts, marks, file, chunk, guides, doors}
  status     s (state), x, y (mm), th (deg), v, w, idx, tgt (goal), at
             (map location the robot stands on), obst, cliff, blk, clf,
             fl, tof, imu, cal, pu (position after a reset on the way:
             1 restored, not confirmed yet, 2 unknown), nm, pv, sv, ev, src, rssi,
             nav {ok, crc, nodes, edges, grid, guides, doors}, gf {on, n, blind, sum, bad}, mem {free, blk, min},
             diag {rst, starts, stk, af, as, loop, wsd, bad, tofus}, rec, up
             (2 - 10 per second; gf: position correction at the guide walls - on, corrections, mm since the last,
             mm of all corrections added up, rejected fits;
             diag: reset reason, starts, free stack of the loop/link/sensor task, failed allocations and size of
             the last, longest loop pause ms, lost hub connections, encoder steps missed left/right,
             longest transfer of a distance sensor frame in us)
  event      seq, line (one JSON line of the robot's console). seq counts from 1 at every robot start;
             on a new connection the robot sends its recent events again. The link drops those it has
             already (same boot, seq not higher) and numbers the rest itself, so events_after() keeps
             working across robot restarts.
  path       v, src (path = taught route, rec = recording, nav = the map
             route the robot is driving), n, nb, marks [{n, x, y, th, idx}]
             followed by binary frames "PATH" + uint16 first point +
             int16 x, y per point (cm): n route points, then nb points of
             the stored route while a new one is recorded
  scan       v, n, followed by binary frames "SCAN" (same layout): the wall points the robot matched to
             guide walls lately (at most once a second)
  binary frames "TOFR" / "TOFS" / "TOFL": the forward / right / left distance sensor while recording (robot_recording.py)
  settings   values {key: {v, mn, mx}}  (switches have only v)
  ack        id, ok, err      answer to a cmd with an id
  file_ok / file_error        name, err

hub -> robot
  welcome
  cmd        c (console command, e.g. "goto kitchen", "at kitchen @90"), id
  key        k (one of 8 2 4 6 7 9 5 0 or space): manual driving. The
             robot stops 0.7 s after the last key (dead-man)
  stop       emergency stop, always accepted
  get        what: path | scan | settings
  set        values {key: number}
  file       name (nav.txt | grid.bin), size, crc (CRC-32), followed by
             binary frames "FILE" + data until size bytes arrived
  reboot
"""

import json
import os
import struct
import threading
import time
import zlib
from collections import deque

from .robot_recording import Recorder, parse_frame

# Without a status message for this long the robot counts as not responding.
STATUS_TIMEOUT_SECONDS = 3.0

DEFAULT_LIMITS = {"nodes": 32, "edges": 50, "verts": 1024, "name": 15,
                  "route_pts": 1500, "marks": 32, "file": 32768, "chunk": 4096}

UPLOAD_NAMES = ("grid.bin", "nav.txt")       # in this order: the map last


def _stopped_by_obstacle(data):
    """True for an event that says something in front of the robot stopped it (not a door, not an edge)."""

    event = data.get("event")
    if event == "waiting":
        return data.get("reason") == "obstacle"
    return event in ("override_blocked", "manual_blocked", "teach_blocked") and data.get("reason") == "obstacle"


class RobotLink:

    def __init__(self, server, max_events=500, log=None, settings_file=None):
        """
        server: remote_audio.RemoteAudioServer (it calls the on_... methods). log: robot_log.RobotLog or None.
        settings_file: JSON file with the settings set here (set_settings); if the robot reports other values after
        it connects, they are sent again (event "settings_restored"). None = not kept.
        """

        self.server = server
        self.log = log
        self.settings_file = settings_file
        self.wanted = self._load_wanted()      # key -> value set here
        self._check_settings = False           # compare the next settings message with `wanted`
        self.tof_quiet_until = 0.0             # time.monotonic(): sensor frame lines up to then were asked for here
        self._lock = threading.RLock()

        self._ws = None
        self.name = None
        self.address = None
        self.firmware = None
        self.limits = dict(DEFAULT_LIMITS)

        self.status = {}                 # last status message
        self.status_time = 0.0           # time.monotonic() of it
        self.settings = {}               # key -> {"v", "mn", "mx"}
        self.path = {"v": 0, "src": "path", "marks": [], "pts": [], "base": []}
        self.scan = {"v": 0, "pts": []}
        self.events = deque(maxlen=max_events)   # (seq, dict or None, raw line); seq numbered by the link
        self._event_count = 0            # last seq given out (never goes back)
        self._robot_seq = 0              # highest event seq of the robot received since its start
        self._boot = None                # boot id from the robot's hello

        # Counters the window polls to see what changed.
        self.rev = {"link": 0, "status": 0, "settings": 0, "path": 0, "scan": 0, "events": 0, "rec": 0}
        self.recording = None            # robot_recording.Recorder: the sensor recording in progress, or the last one

        self._pending = {}               # "PATH" / "SCAN" -> header being filled
        self._acks = {}                  # command id -> [Event, result]
        self._next_id = 1
        self._file_events = {}           # file name -> [Event, result]
        self._upload_lock = threading.Lock()

        self.on_event = None             # optional callback(dict) for robot events

        server.robot = self

    # --------------------------------------------------------
    # State
    # --------------------------------------------------------

    @property
    def connected(self):
        return self._ws is not None

    @property
    def responding(self):
        """Connected and a status message arrived recently."""

        return self._ws is not None and \
            time.monotonic() - self.status_time < STATUS_TIMEOUT_SECONDS

    def snapshot(self):
        """Copy of what the window needs for one refresh."""

        with self._lock:
            return {
                "connected": self._ws is not None,
                "responding": self.responding,
                "name": self.name,
                "address": self.address,
                "firmware": self.firmware,
                "limits": dict(self.limits),
                "status": dict(self.status),
                "status_age": time.monotonic() - self.status_time if self.status else None,
                "rev": dict(self.rev),
            }

    def pose(self):
        """(x mm, y mm, heading deg) in the homebase frame, or None."""

        with self._lock:
            s = self.status
            if not s:
                return None
            return (s.get("x", 0.0), s.get("y", 0.0), s.get("th", 0.0))

    @property
    def state(self):
        """IDLE, FOLLOW, ALIGN, OVERRIDE, MANUAL, TEACH, SCAN, CAL - or None without a robot."""

        return self.status.get("s") if self.responding else None

    @property
    def location(self):
        """Name of the map location the robot stands on, or None."""

        return (self.status.get("at") or None) if self.status else None

    @property
    def target(self):
        """Name of the location the robot is driving to, or None."""

        return (self.status.get("tgt") or None) if self.status else None

    def route(self):
        """Points (mm, homebase frame) of the map route in progress, [] if there is none."""

        with self._lock:
            return list(self.path["pts"]) if self.path.get("src") == "nav" else []

    def events_after(self, seq):
        """Events with a sequence number above seq: [(seq, dict or None, line)]."""

        with self._lock:
            return [e for e in self.events if e[0] > seq]

    def last_event_seq(self):
        """Sequence number of the newest event (-1 if there is none): pass it to events_after()."""

        with self._lock:
            return self.events[-1][0] if self.events else -1

    def map_matches(self, nav_txt):
        """True if the robot holds exactly this nav.txt (bytes)."""

        nav = self.status.get("nav") or {}

        return bool(nav.get("ok")) and nav.get("crc") == zlib.crc32(nav_txt)

    # --------------------------------------------------------
    # Commands (any thread)
    # --------------------------------------------------------

    def _send(self, message):

        ws = self._ws

        if ws is None:
            return False

        if not isinstance(message, (bytes, bytearray)):
            message = json.dumps(message, separators=(",", ":"))

        return self.server.send_to(ws, message)

    def command(self, text, wait=None):
        """
        Send a console command such as "goto kitchen" or "at home".
        wait: seconds to wait for the robot's acknowledgement.
        Returns (ok, error text). Without wait: (sent, "").
        The command is only queued on the robot; what it does with it
        arrives as events.
        """

        with self._lock:
            cid = self._next_id
            self._next_id += 1
            entry = [threading.Event(), None]
            if wait:
                self._acks[cid] = entry

        if not self._send({"type": "cmd", "c": str(text), "id": cid}):
            self._acks.pop(cid, None)
            return False, "robot not connected"

        if not wait:
            return True, ""

        done = entry[0].wait(wait)
        self._acks.pop(cid, None)

        if not done:
            return False, "no answer from the robot"

        return bool(entry[1].get("ok")), str(entry[1].get("err") or "")

    def key(self, key):
        """Manual driving: 8 2 4 6 7 9, 5 or space = stop, 0 = rejoin the path. Repeat while held."""

        return self._send({"type": "key", "k": str(key)[:1]})

    def stop(self):
        """Emergency stop."""

        return self._send({"type": "stop"})

    def goto(self, target, wait=2.0):
        return self.command(f"goto {target}", wait=wait)

    def at(self, name, heading_deg=None, wait=2.0):
        """Tell the robot it stands on this location (heading in degrees, homebase frame)."""

        text = f"at {name}" if heading_deg is None else f"at {name} @{heading_deg:.1f}"

        return self.command(text, wait=wait)

    def place(self, x_mm, y_mm, heading_deg, wait=2.0):
        """Tell the robot it stands here (homebase frame), anywhere on the map. Only while it stands."""

        return self.command(f"place {x_mm:.0f} {y_mm:.0f} {heading_deg:.1f}", wait=wait)

    def request(self, what):
        """Ask the robot to send its path, scan or settings again."""

        return self._send({"type": "get", "what": what})

    def set_settings(self, values, keep=True):
        """
        values: {key: number or bool}. The robot answers with the values it uses.
        keep: remember them (settings_file), to send them again if the robot loses them.
        """

        clean = {k: (bool(v) if isinstance(v, bool) else float(v)) for k, v in values.items()}

        if keep:
            with self._lock:
                self.wanted.update(clean)
            self._save_wanted()
        if self.log is not None:
            self.log.write("set", values=clean)

        return self._send({"type": "set", "values": clean})

    # ---- settings kept on the hub ----

    def _load_wanted(self):
        if not self.settings_file or not os.path.exists(self.settings_file):
            return {}
        try:
            with open(self.settings_file, encoding="utf-8") as f:
                data = json.load(f)
            return {k: v for k, v in data.items() if isinstance(v, (bool, int, float))}
        except (OSError, ValueError, AttributeError) as error:
            print("[ROBOT] cannot read", self.settings_file, error)
            return {}

    def _save_wanted(self):
        if not self.settings_file:
            return
        try:
            os.makedirs(os.path.dirname(self.settings_file), exist_ok=True)
            with self._lock:
                data = dict(sorted(self.wanted.items()))
            with open(self.settings_file, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=1)
        except OSError as error:
            print("[ROBOT] cannot write", self.settings_file, error)

    def _settings_arrived(self, values):
        """
        A settings message (lock held). The first one after connecting is compared with the values set here: what
        differs is sent again. Later ones answer a "set": the values the robot really uses (limits) are kept.
        Returns the values sent again, {} if none.
        """

        def same(a, b):
            if isinstance(b, bool) or isinstance(a, bool):
                return bool(a) == bool(b)
            try:
                return abs(float(a) - float(b)) < 1e-3
            except (TypeError, ValueError):
                return False

        if self._check_settings:
            self._check_settings = False
            return {k: w for k, w in self.wanted.items()
                    if k in values and isinstance(values[k], dict) and not same(values[k].get("v"), w)}

        changed = False
        for k in list(self.wanted):
            if k not in values:                        # a setting this firmware does not have
                del self.wanted[k]
                changed = True
                continue
            v = values[k].get("v") if isinstance(values[k], dict) else None
            if v is not None and not same(v, self.wanted[k]):
                self.wanted[k] = bool(v) if isinstance(self.wanted[k], bool) else v
                changed = True
        if changed:
            threading.Thread(target=self._save_wanted, daemon=True).start()
        return {}

    def record_start(self, folder):
        """Start recording the distance sensor into a new file in `folder`. Returns (ok, error text)."""

        if not self.responding:
            return False, "robot not connected"

        try:
            recorder = Recorder(folder, {"robot": self.name, "firmware": self.firmware,
                                         "nav_crc": (self.status.get("nav") or {}).get("crc")})
        except OSError as error:
            return False, f"cannot write the recording ({error})"

        with self._lock:
            if self.recording is not None:
                self.recording.close()
            self.recording = recorder
            self.rev["rec"] += 1

        ok, err = self.command("tofrec on", wait=2.0)
        if not ok:
            recorder.close()

        return ok, err

    def record_stop(self):
        """End the recording. Returns the Recorder (its file is closed) or None."""

        self.command("tofrec off")

        with self._lock:
            recorder = self.recording
            if recorder is not None:
                recorder.close()
            self.rev["rec"] += 1

        return recorder

    @property
    def recording_on(self):
        return self.recording is not None and self.recording.open

    def reboot(self):
        return self._send({"type": "reboot"})

    def upload(self, files, timeout=10.0):
        """
        Send navigation files to the robot: {"nav.txt": bytes, "grid.bin": bytes}
        (grid.bin is optional). The robot checks each file before it
        replaces its copy and refuses while it is driving.
        Blocks until the robot answered; returns (ok, message).
        """

        unknown = [n for n in files if n not in UPLOAD_NAMES]
        if unknown:
            return False, f"cannot upload {', '.join(unknown)}"

        if not self.connected:
            return False, "robot not connected"

        max_size = int(self.limits.get("file", DEFAULT_LIMITS["file"]))
        chunk = int(self.limits.get("chunk", DEFAULT_LIMITS["chunk"]))

        for name, data in files.items():
            if len(data) > max_size:
                return False, f"{name} is too large for the robot ({len(data)} > {max_size} bytes)"

        with self._upload_lock:

            for name in UPLOAD_NAMES:

                if name not in files:
                    continue

                data = bytes(files[name])
                entry = [threading.Event(), None]
                self._file_events[name] = entry

                try:
                    ok = self._send({"type": "file", "name": name, "size": len(data),
                                     "crc": zlib.crc32(data)})

                    for offset in range(0, len(data), chunk):
                        ok = ok and self._send(b"FILE" + data[offset:offset + chunk])

                    if not ok:
                        return False, "robot not connected"

                    if not entry[0].wait(timeout):
                        return False, f"{name}: no answer from the robot"

                    if entry[1].get("type") != "file_ok":
                        return False, f"{name}: {_upload_error(entry[1].get('err'))}"

                finally:
                    self._file_events.pop(name, None)

        return True, "stored on the robot: " + ", ".join(n for n in UPLOAD_NAMES if n in files)

    # --------------------------------------------------------
    # Called by the server (asyncio thread)
    # --------------------------------------------------------

    def on_connect(self, ws, name, hello, address):

        with self._lock:
            if self._ws is not None and self._ws is not ws:
                print(f"[ROBOT] {name} replaces the connection of {self.name}")

            self._ws = ws
            self._check_settings = bool(self.wanted)
            self.name = name
            self.address = address
            self.firmware = hello.get("fw")
            boot = hello.get("boot")
            restarted = self._boot is not None and boot != self._boot
            if boot is None or boot != self._boot:   # robot restarted (or too old to tell): its seq starts again
                self._robot_seq = 0
            self._boot = boot
            silent = round(time.monotonic() - self.status_time, 1) if self.status_time else None
            if self.recording is not None and self.recording.open:
                # The old connection was never closed (the robot crashed or lost the WiFi). The robot does not
                # record any more: without this, the window would show a recording that gets no more frames.
                self.recording.close()
                self.rev["rec"] += 1
            if self.log is not None:
                if restarted:
                    self.log.write("restart", silent_s=silent, last_status=self.status)
                self.log.write("connect", name=name, address=str(address), fw=self.firmware, boot=boot,
                               restarted=restarted)
            limits = dict(DEFAULT_LIMITS)
            limits.update({k: v for k, v in (hello.get("limits") or {}).items()
                           if isinstance(v, int)})
            self.limits = limits
            self.status = {}
            self.status_time = 0.0
            self._pending.clear()
            self.rev["link"] += 1

        print(f"[ROBOT] {name}: firmware {self.firmware or '?'}, "
              f"{limits['nodes']} locations / {limits['edges']} paths")
        if restarted:
            print(f"[ROBOT] {name} has RESTARTED" +
                  (f" (last message {silent:.0f} s ago)" if silent is not None else ""))

    def on_disconnect(self, ws):

        with self._lock:
            if ws is not self._ws:
                return

            # First the recording, then the link: whoever sees "not connected" (without the lock)
            # must not find a recording that is still open.
            if self.recording is not None:           # the robot ends its recording with the connection
                self.recording.close()
                self.rev["rec"] += 1
            self._ws = None
            self._pending.clear()
            self.rev["link"] += 1
            if self.log is not None:
                self.log.write("disconnect", last_status=self.status, silent_s=round(
                    time.monotonic() - self.status_time, 1) if self.status_time else None)

            waiting = list(self._acks.values()) + list(self._file_events.values())

        for entry in waiting:                # nobody waits for a robot that is gone
            entry[1] = {"ok": False, "err": "robot disconnected", "type": "file_error"}
            entry[0].set()

    def on_message(self, ws, msg):

        if ws is not self._ws:
            return

        kind = msg.get("type")
        callback = None

        with self._lock:

            if kind == "status":
                self.status = msg
                self.status_time = time.monotonic()
                self.rev["status"] += 1
                if self.log is not None:
                    self.log.status(msg)

            elif kind == "event":
                robot_seq = int(msg.get("seq", 0))
                if robot_seq <= self._robot_seq:
                    return                               # sent again after a reconnect: already here
                self._robot_seq = robot_seq
                line = str(msg.get("line", ""))
                try:
                    data = json.loads(line)
                    if not isinstance(data, dict):
                        data = None
                except ValueError:
                    data = None
                if self.log is not None:
                    self.log.write("event", seq=robot_seq, data=data if data is not None else line)
                    if data is not None and _stopped_by_obstacle(data):
                        self._send({"type": "cmd", "c": "tof", "id": 0})   # its sensor frame goes into the log too
                        self.tof_quiet_until = time.monotonic() + 3.0
                if data is not None and data.get("event") == "tofrec" and data.get("on") \
                        and isinstance(data.get("side"), dict):
                    with self._lock:                       # frames are written under the same lock
                        rec = self.recording
                        if rec is not None and hasattr(rec, "update_meta"):
                            rec.update_meta(side=data["side"])  # for the replay: were the side sensors calibrated
                self._event_count += 1
                self.events.append((self._event_count, data, line))
                self.rev["events"] += 1
                if data is not None:
                    callback = (self.on_event, data)

            elif kind == "settings":
                values = msg.get("values")
                if isinstance(values, dict):
                    self.settings = values
                    self.rev["settings"] += 1
                    if self.log is not None:
                        self.log.write("settings", values={k: v.get("v") for k, v in values.items()
                                                           if isinstance(v, dict)})
                    restore = self._settings_arrived(values)
                    if restore:
                        # The robot lost settings set here (its flash, a firmware update): send them again
                        self._send({"type": "set", "values": restore})
                        data = {"event": "settings_restored", "values": restore,
                                "robot": {k: values[k].get("v") for k in restore}}
                        if self.log is not None:
                            self.log.write("event", seq=0, data=data)
                        self._event_count += 1
                        self.events.append((self._event_count, data, json.dumps(data)))
                        self.rev["events"] += 1

            elif kind in ("path", "scan"):
                tag = kind.upper()
                total = int(msg.get("n", 0)) + int(msg.get("nb", 0))
                msg["_pts"] = [None] * total
                msg["_got"] = 0
                self._pending[tag] = msg
                if total == 0:
                    self._finish_points(tag)

            elif kind == "ack":
                entry = self._acks.get(msg.get("id"))
                if entry is not None:
                    entry[1] = msg
                    entry[0].set()

            elif kind in ("file_ok", "file_error"):
                entry = self._file_events.get(msg.get("name"))
                if entry is not None:
                    entry[1] = msg
                    entry[0].set()

        if callback and callback[0] is not None:
            try:
                callback[0](callback[1])
            except Exception as error:  # noqa: BLE001
                print("[ROBOT] event callback failed:", repr(error))

    def on_binary(self, ws, data):

        if ws is not self._ws or len(data) < 6:
            return

        tag = data[:4].decode("ascii", "replace")

        if tag in ("TOFR", "TOFS", "TOFL"):         # forward / right / left distance sensor
            frame = parse_frame(data)
            with self._lock:
                if frame is not None and self.recording is not None and self.recording.open:
                    self.recording.add(frame)
                    self.rev["rec"] += 1
            return

        with self._lock:

            head = self._pending.get(tag)
            if head is None:
                return

            first = struct.unpack_from("<H", data, 4)[0]
            count = (len(data) - 6) // 4
            pts = head["_pts"]

            if first + count > len(pts):
                return

            values = struct.unpack_from(f"<{count * 2}h", data, 6)

            for i in range(count):                  # centimetres -> mm
                if pts[first + i] is None:
                    head["_got"] += 1
                pts[first + i] = (values[2 * i] * 10.0, values[2 * i + 1] * 10.0)

            if head["_got"] >= len(pts):
                self._finish_points(tag)

    def _finish_points(self, tag):

        head = self._pending.pop(tag)
        pts = head["_pts"]

        if tag == "PATH":
            n = int(head.get("n", 0))
            self.path = {"v": head.get("v", 0), "src": head.get("src", "path"),
                         "marks": head.get("marks") or [], "pts": pts[:n], "base": pts[n:]}
            self.rev["path"] += 1
        else:
            self.scan = {"v": head.get("v", 0), "pts": pts}
            self.rev["scan"] += 1


def _upload_error(code):

    return {
        "robot_not_idle": "the robot is busy (stop it first)",
        "crc_mismatch": "the data was damaged on the way",
        "bad_size": "the file is too large for the robot",
        "out_of_memory": "the robot is out of memory",
        "write_failed": "the robot could not write the file",
        "rename_failed": "the robot could not write the file",
        "timeout": "the transfer stopped",
        "bad_grid_file": "the robot does not accept the grid file",
        "robot disconnected": "the robot disconnected",
    }.get(code, f"the robot refused the file ({code})")
