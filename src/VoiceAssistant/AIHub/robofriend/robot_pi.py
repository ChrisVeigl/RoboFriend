"""
The real robot's Raspberry Pi: face, ears, sounds, camera tilt and live camera.

The Pi runs src/Pi/robofriend.py with a small web server (Flask, port
8765) and mjpg-streamer for the camera (port 8080). This module talks to
both over HTTP; the robot does not have to connect to the assistant.

    GET  /get/status                     battery, IR sensors, cameraPos, earColor  (polled: online or not)
    POST /face/set/<x>/<y>/<smile>       eyes -100..100, mouth -100 (sad) .. 100 (happy)
    POST /ear/color/<r>/<g>/<b>          0..255
    POST /sound/play/data/<path>         a .wav below the Pi's data folder (random/horn.wav)
    GET  /sound/get/random               the files in data/random
    POST /camera/change/<step>           tilt the camera (+ = up), 10..150
    POST /move/flex/<l>/<r>/<duration>   wheel speeds -255..255 for the Teensy
    POST /move/stop
    GET  :8080/?action=stream            MJPEG live stream
    GET  :8080/?action=snapshot          one JPEG

Everything that changes something on the robot is queued and sent by a
worker thread, so callers (the assistant, the window) never wait for the
network. The face and ears follow the assistant's mood (show_mood); the
mood is sent again when the robot comes online.
"""

import json
import queue
import random
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

from . import settings as S

CAMERA_MIN, CAMERA_MAX = 10, 150         # servo range of the Pi (ioWarriorModule)


class RobotPi:

    def __init__(self, host, api_port=8765, stream_port=8080, poll_seconds=2.0, timeout=2.0):

        self.api_port = api_port
        self.stream_port = stream_port
        self.poll_seconds = poll_seconds
        self.timeout = timeout
        self.host = (host or "").strip()

        self.status = {}                 # last answer of /get/status
        self.status_time = 0.0           # time.monotonic() of it
        self.online = False
        self.rev = 0                     # counts status changes and online/offline (the window polls it)
        self.mood = None                 # mood shown on the face (sent again when the robot comes online)
        self.camera_pos = None           # own estimate between status polls
        self.ear_color = None            # (r, g, b) 0..255 last set from here
        self._sounds = None              # cached list of data/random

        self._lock = threading.Lock()
        self._jobs = queue.Queue(maxsize=50)
        self._wake = threading.Event()
        self._run = False
        self._threads = []

    # --------------------------------------------------------
    # Addresses
    # --------------------------------------------------------

    def _base(self, port):
        host = self.host
        if ":" in host and not host.startswith("["):       # IPv6 literal
            host = f"[{host}]"
        return f"http://{host}:{port}"

    @property
    def api_url(self):
        return self._base(self.api_port)

    @property
    def stream_url(self):
        return self._base(self.stream_port) + "/?action=stream"

    @property
    def snapshot_url(self):
        return self._base(self.stream_port) + "/?action=snapshot"

    def set_host(self, host):
        """Another address (from the window). The robot counts as offline until it answers there."""

        host = (host or "").strip()
        with self._lock:
            if host == self.host:
                return
            self.host = host
            self.status, self.online, self._sounds = {}, False, None
            self.rev += 1
        self._wake.set()

    # --------------------------------------------------------
    # Start / stop
    # --------------------------------------------------------

    def start(self):

        if self._run:
            return
        self._run = True
        for target, name in ((self._poll_loop, "robot-pi-poll"), (self._job_loop, "robot-pi-send")):
            t = threading.Thread(target=target, name=name, daemon=True)
            t.start()
            self._threads.append(t)

    def stop(self):
        self._run = False
        self._wake.set()
        try:
            self._jobs.put_nowait(None)
        except queue.Full:
            pass

    # --------------------------------------------------------
    # HTTP
    # --------------------------------------------------------

    def _request(self, path, method="GET", timeout=None):
        """Blocking request to the Pi's web server. Returns the body (bytes) or raises."""

        if not self.host:
            raise OSError("no robot address")
        req = urllib.request.Request(self.api_url + path, data=b"" if method == "POST" else None,
                                     method=method)
        with urllib.request.urlopen(req, timeout=timeout or self.timeout) as answer:
            return answer.read()

    def _post(self, path):
        """Queue a command for the worker thread. False if the robot is offline (nothing is queued)."""

        if not self.online:
            return False
        try:
            self._jobs.put_nowait(path)
            return True
        except queue.Full:
            print("[ROBOT PI] Too many commands queued, dropped:", path)
            return False

    def _job_loop(self):

        while self._run:
            path = self._jobs.get()
            if path is None:
                continue
            try:
                answer = self._request(path, "POST").decode("utf-8", "replace").strip()
                if answer != "OK":
                    print(f"[ROBOT PI] {path}: {answer}")
            except Exception as error:  # noqa: BLE001
                print(f"[ROBOT PI] {path} failed: {error}")

    def _poll_loop(self):

        while self._run:
            self._wake.clear()
            host = self.host
            try:
                data = json.loads(self._request("/get/status").decode("utf-8", "replace"))
                ok = isinstance(data, dict)
            except Exception:  # noqa: BLE001
                data, ok = {}, False

            came_online = False
            with self._lock:
                if host == self.host:                        # the address was not changed meanwhile
                    if ok:
                        self.status = data
                        self.status_time = time.monotonic()
                        if "cameraPos" in data:
                            self.camera_pos = data["cameraPos"]
                        came_online = not self.online
                        self.online = True
                        self.rev += 1
                    elif self.online and time.monotonic() - self.status_time > 2.5 * self.poll_seconds:
                        self.online = False                  # one lost answer is not enough
                        self.rev += 1
                        print(f"[ROBOT PI] Robot at {host} went offline.")

            if came_online:
                print(f"[ROBOT PI] Robot online at {host}.")
                if self.mood:
                    self.show_mood(self.mood)                # the Pi starts with its own face

            self._wake.wait(self.poll_seconds)

    # --------------------------------------------------------
    # Face, ears, sounds, camera
    # --------------------------------------------------------

    def show_mood(self, mood):
        """Face and ear colour for grumpy / neutral / happy (settings.ROBOT_PI_MOODS). No sound."""

        self.mood = mood
        look = S.ROBOT_PI_MOODS.get(mood)
        if not look:
            return False
        x, y, smile = look["face"]
        ok = self._post(f"/face/set/{int(x)}/{int(y)}/{int(smile)}")
        self.set_ears(*look["ears"])
        return ok

    def set_ears(self, r, g, b):
        """Ear colour, 0..255 per channel."""

        rgb = tuple(max(0, min(255, int(v))) for v in (r, g, b))
        self.ear_color = rgb
        return self._post("/ear/color/{}/{}/{}".format(*rgb))

    def play_sound(self, path):
        """A .wav below the Pi's data folder, e.g. "random/horn.wav"."""

        return self._post("/sound/play/data/" + urllib.parse.quote(path.strip("/")))

    def play_event(self, kind):
        """The sound for an event (settings.ROBOT_PI_SOUNDS): obstacle, happy, grumpy."""

        files = S.ROBOT_PI_SOUNDS.get(kind) or []
        if not files or not self.online:
            return False
        path = random.choice(files)
        print(f"[ROBOT PI] Sound for {kind}: {path}")
        return self.play_sound(path)

    def sounds(self):
        """Sound files in the Pi's data/random folder (asked once, blocking). [] if offline."""

        if self._sounds is None and self.online:
            try:
                names = json.loads(self._request("/sound/get/random").decode("utf-8", "replace"))
                self._sounds = sorted(str(n) for n in names if str(n).lower().endswith(".wav"))
            except Exception as error:  # noqa: BLE001
                print("[ROBOT PI] Cannot read the sound list:", error)
                return []
        return list(self._sounds or [])

    def tilt(self, step):
        """
        Tilt the camera by step (+ = up). Returns (sent, old position, new position);
        old == new means the camera is already at the end.
        """

        old = self.camera_pos if self.camera_pos is not None else self.status.get("cameraPos")
        lo = self.status.get("cameraMin", CAMERA_MIN)
        hi = self.status.get("cameraMax", CAMERA_MAX)
        new = None if old is None else max(lo, min(hi, old + step))
        if old is not None and new == old:
            return self.online, old, new
        sent = self._post(f"/camera/change/{int(step)}")
        if sent and new is not None:
            self.camera_pos = new
        return sent, old, new

    def move(self, left, right, duration=0):
        """Wheel speeds -255..255 for the Teensy; duration in its control steps (0 = until stopped)."""

        return self._post(f"/move/flex/{int(left)}/{int(right)}/{int(duration)}")

    def move_stop(self):
        return self._post("/move/stop")

    def snapshot(self, timeout=3.0):
        """One JPEG from the live camera (blocking), or None."""

        if not self.online:
            return None
        try:
            with urllib.request.urlopen(self.snapshot_url, timeout=timeout) as answer:
                data = answer.read()
            return data if data[:2] == b"\xff\xd8" else None
        except Exception as error:  # noqa: BLE001
            print("[ROBOT PI] No camera picture:", error)
            return None


class MjpegReader:
    """
    Reads an MJPEG stream (mjpg-streamer) in a thread and keeps the newest
    frame. The window polls latest(); reading stops with stop().
    """

    def __init__(self, url_func, timeout=5.0):

        self.url_func = url_func          # returns the stream URL (the address may change)
        self.timeout = timeout
        self.frame = None                 # JPEG bytes, None until the first one after start()
        self.frame_time = 0.0             # time.monotonic() when it arrived
        self.count = 0                    # frames received (the window compares it)
        self.error = None
        self._generation = 0              # a stopped reader thread ends even if a new one was started meanwhile
        self._run = False

    def start(self):
        if self._run:
            return
        self._run = True
        self._generation += 1
        self.frame = None                 # an old picture must not look like a live one
        self.error = None
        threading.Thread(target=self._loop, args=(self._generation,), name="robot-pi-stream",
                         daemon=True).start()

    def stop(self):
        self._run = False
        self._generation += 1

    @property
    def running(self):
        return self._run

    def latest(self):
        return self.count, self.frame

    def _loop(self, generation):

        def alive():
            return self._generation == generation

        while alive():
            try:
                with urllib.request.urlopen(self.url_func(), timeout=self.timeout) as stream:
                    self.error = None
                    buffer = b""
                    while alive():
                        chunk = stream.read1(65536) if hasattr(stream, "read1") else stream.read(4096)
                        if not chunk:
                            break
                        buffer += chunk
                        # JPEG start / end markers; the multipart headers between them are skipped
                        while True:
                            start = buffer.find(b"\xff\xd8")
                            end = buffer.find(b"\xff\xd9", start + 2) if start >= 0 else -1
                            if start < 0 or end < 0:
                                break
                            if not alive():
                                return
                            self.frame = buffer[start:end + 2]
                            self.frame_time = time.monotonic()
                            self.count += 1
                            buffer = buffer[end + 2:]
                        if len(buffer) > 2_000_000:          # garbage: start again
                            buffer = b""
            except Exception as error:  # noqa: BLE001
                if alive():
                    self.error = str(error)
            if alive():
                time.sleep(1.0)
