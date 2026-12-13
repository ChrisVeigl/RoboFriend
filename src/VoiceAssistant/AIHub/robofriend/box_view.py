"""
Pictures for the screens of the push-to-talk devices (ESP32-S3-BOX, ESP-VoCat).

The box switches its screen between the robot eyes, the robot's live
camera and a section of the map around the robot. For the camera and the
map it asks the assistant for pictures (remote_audio.py, "view"). They are
made here, in the size of the device's screen, as small JPEGs:

    camera  the robot Pi's mjpg-streamer stream (robot_pi.MjpegReader),
            cropped and scaled to the screen. The stream is only read
            while a device looks at it.
    map     the floor plan around the robot, with the paths, the route in
            progress, the target, the trail and the robot. A new picture
            is made only when something on it changed: nothing is sent
            while the robot stands still.

To save WiFi time, a device gets the next picture only after it showed
the last one ("view_ack"; after ACK_TIMEOUT_SECONDS without an answer the
next one is sent anyway), and not faster than the frame rate set in
settings.py (BOX_VIEW_*). Nothing at all is sent while the eyes are shown.

No GUI code here; started by voice_assistant.py.
"""

import io
import json
import math
import threading
import time
from collections import deque

from .robot_map import RobotMap, is_junction

try:
    from PIL import Image, ImageDraw, ImageFont, ImageOps
except ImportError:                          # no pictures without Pillow
    Image = None

ACK_TIMEOUT_SECONDS = 3.0
STALE_SECONDS = 3.0                          # camera: no new frame for this long = "no picture"
MAP_CHECK_SECONDS = 5.0                      # how often the map files are checked for a new export

STATE_TEXT = {
    "IDLE": "Ready", "FOLLOW": "Driving", "ALIGN": "Turning", "OVERRIDE": "Paused",
    "MANUAL": "Manual driving", "TEACH": "Teaching", "SCAN": "Scanning", "CAL": "Calibrating",
}

MAP_COLORS = {
    "bg": (221, 221, 221), "path": (21, 101, 192), "node": (106, 27, 154), "home": (239, 108, 0),
    "route": (255, 111, 0), "trail": (46, 125, 50), "robot": (216, 27, 96), "robot_old": (136, 136, 136),
    "target": (255, 214, 0), "text": (34, 34, 34), "bar": (0, 0, 0),
}


def _font(size):
    try:
        return ImageFont.load_default(size=size)     # Pillow >= 10.1 with FreeType
    except (TypeError, OSError, AttributeError):
        return ImageFont.load_default()


def encode_jpeg(image, quality, max_bytes):
    """JPEG bytes of a PIL image; the quality is lowered until it fits max_bytes."""

    while True:
        out = io.BytesIO()
        image.save(out, "JPEG", quality=quality)
        data = out.getvalue()
        if len(data) <= max_bytes or quality <= 20:
            return data
        quality -= 15


def camera_picture(jpeg, w, h):
    """A camera frame (JPEG bytes) cropped and scaled to fill w x h (centre kept)."""

    im = Image.open(io.BytesIO(jpeg))
    im.draft("RGB", (w, h))                   # JPEG decodes at 1/2, 1/4 ... size: fast
    return ImageOps.fit(im.convert("RGB"), (w, h), Image.Resampling.BILINEAR)


class Viewer:
    """One device that shows the camera or the map."""

    def __init__(self, screen, w, h, round_screen):
        self.screen = screen
        self.w, self.h = w, h
        self.round = round_screen
        self.waiting_since = None            # time a picture was sent and not acknowledged yet
        self.last_sent = 0.0
        self.last_count = -1                 # camera: frame number sent last
        self.last_key = None                 # map: what the last picture showed
        self.info = None                     # view_info text sent last
        self.sent = 0                        # pictures sent
        self.bytes = 0


class DeviceViews:

    def __init__(self, server, pi=None, link=None, floorplan_dir=None, camera_fps=8.0, camera_quality=60,
                 map_fps=4.0, map_quality=75, map_span_m=4.0, max_bytes=60000):
        """
        server: remote_audio.RemoteAudioServer; pi: robot_pi.RobotPi or None (camera);
        link: robot_link.RobotLink or None (robot position); floorplan_dir: the robot's map.
        map_span_m: metres of the map across the screen width.
        """

        self.server = server
        self.pi = pi
        self.link = link
        self.floorplan_dir = floorplan_dir
        self.camera_fps = camera_fps
        self.camera_quality = camera_quality
        self.map_fps = map_fps
        self.map_quality = map_quality
        self.map_span_m = map_span_m
        self.max_bytes = max_bytes

        self._viewers = {}                   # websocket -> Viewer
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._run = False

        self._reader = None
        if pi is not None:
            from .robot_pi import MjpegReader
            self._reader = MjpegReader(lambda: pi.stream_url)
        self._camera_cache = (None, None)    # ((frame count, w, h), jpeg)
        self._camera_seen = (-1, 0.0)        # (frame count, time it arrived)

        self._map = None
        self._map_checked = 0.0
        self._bg = None                      # (PIL image, extent in metres) of the floor plan
        self._trail = deque(maxlen=400)      # robot positions in the map frame (m)
        self._fonts = {}

        server.views = self

    # --------------------------------------------------------
    # Called by the server (its asyncio thread)
    # --------------------------------------------------------

    def on_view(self, ws, msg):

        screen = msg.get("screen")
        try:
            w = max(32, min(480, int(msg.get("w", 320))))
            h = max(32, min(480, int(msg.get("h", 240))))
        except (TypeError, ValueError):
            w, h = 320, 240

        with self._lock:
            if screen in ("camera", "map"):
                self._viewers[ws] = Viewer(screen, w, h, bool(msg.get("round")))
                print(f"[VIEW] {self.server.client_name(ws)} shows the {screen} ({w}x{h})")
            elif self._viewers.pop(ws, None) is not None:
                print(f"[VIEW] {self.server.client_name(ws)} shows the eyes")
        self._wake.set()

    def on_ack(self, ws):

        with self._lock:
            viewer = self._viewers.get(ws)
            if viewer is not None:
                viewer.waiting_since = None
        self._wake.set()

    def on_disconnect(self, ws):

        with self._lock:
            self._viewers.pop(ws, None)
        self._wake.set()

    # --------------------------------------------------------
    # Start / stop
    # --------------------------------------------------------

    def start(self):

        if self._run:
            return
        if Image is None:
            print("[VIEW] Pillow is not installed: no camera or map pictures for the devices.")
        self._run = True
        threading.Thread(target=self._loop, name="box-view", daemon=True).start()

    def stop(self):
        self._run = False
        self._wake.set()
        if self._reader is not None:
            self._reader.stop()

    def viewers(self):
        """[(name, screen, pictures sent, bytes sent)] for status displays and tests."""

        with self._lock:
            return [(self.server.client_name(ws), v.screen, v.sent, v.bytes) for ws, v in self._viewers.items()]

    # --------------------------------------------------------
    # Worker thread
    # --------------------------------------------------------

    def _loop(self):

        while self._run:
            self._wake.wait(0.05)
            self._wake.clear()
            try:
                self._step()
            except Exception as error:  # noqa: BLE001  (keep the thread alive)
                print("[VIEW] Error:", repr(error))
                time.sleep(1.0)

    def _step(self):

        now = time.monotonic()
        self._follow_robot()

        with self._lock:
            viewers = list(self._viewers.items())

        # the camera stream is only read while somebody looks at it
        if self._reader is not None:
            wanted = any(v.screen == "camera" for _, v in viewers)
            if wanted and not self._reader.running:
                self._reader.start()
            elif not wanted and self._reader.running:
                self._reader.stop()
                self._camera_cache = (None, None)

        if not viewers or Image is None:
            return

        for ws, viewer in viewers:

            if viewer.waiting_since is not None:
                if now - viewer.waiting_since < ACK_TIMEOUT_SECONDS:
                    continue
                viewer.waiting_since = None          # acknowledgement lost: go on

            if viewer.screen == "camera":
                self._camera_step(ws, viewer, now)
            else:
                self._map_step(ws, viewer, now)

    def _info(self, ws, viewer, text):
        """Tell the device why there is no picture (only when the text changes)."""

        if text != viewer.info:
            viewer.info = text
            self.server.send_to(ws, json.dumps({"type": "view_info", "screen": viewer.screen, "text": text}))

    def _send(self, ws, viewer, jpeg, now):

        viewer.waiting_since = now
        viewer.last_sent = now
        viewer.sent += 1
        viewer.bytes += len(jpeg)
        self.server.send_frame(ws, {"type": "frame", "screen": viewer.screen, "bytes": len(jpeg),
                                    "w": viewer.w, "h": viewer.h}, jpeg)

    # ---- camera ----

    def _camera_step(self, ws, viewer, now):

        if self.pi is None:
            self._info(ws, viewer, "no robot camera")
            return

        count, frame = self._reader.latest()

        if count != self._camera_seen[0]:
            self._camera_seen = (count, now)

        if frame is None or now - self._camera_seen[1] > STALE_SECONDS:
            if not self.pi.online:
                self._info(ws, viewer, "robot camera offline")
            elif self._reader.error:
                self._info(ws, viewer, "no camera picture")
            elif frame is not None:
                self._info(ws, viewer, "camera picture stopped")
            return

        self._info(ws, viewer, "")

        if count == viewer.last_count or now - viewer.last_sent < 1.0 / self.camera_fps:
            return

        key = (count, viewer.w, viewer.h)
        if self._camera_cache[0] == key:             # same frame, same size: made for another device
            jpeg = self._camera_cache[1]
        else:
            try:
                jpeg = encode_jpeg(camera_picture(frame, viewer.w, viewer.h), self.camera_quality, self.max_bytes)
            except OSError:                          # a broken frame of the stream
                viewer.last_count = count
                return
            self._camera_cache = (key, jpeg)

        viewer.last_count = count
        self._send(ws, viewer, jpeg, now)

    # ---- map ----

    def _robot_map(self):

        now = time.monotonic()

        if self.floorplan_dir and now - self._map_checked > MAP_CHECK_SECONDS:
            self._map_checked = now
            if self._map is None:
                self._map = RobotMap(self.floorplan_dir)
                self._load_background()
            elif self._map.changed_on_disk():
                self._map.reload()
                self._load_background()

        return self._map

    def _load_background(self):

        self._bg = None
        if Image is None or self._map is None or not self._map.picture:
            return
        try:
            self._bg = (Image.open(self._map.picture[0]).convert("RGB"), self._map.picture[1])
        except OSError as error:
            print("[VIEW] Cannot read the floor plan picture:", repr(error))

    def _follow_robot(self):
        """Keep the robot's trail (also while nobody looks, so the map shows where it came from)."""

        robot_map = self._robot_map()
        pose = self.link.pose() if self.link is not None and self.link.connected else None

        if pose is None or robot_map is None:
            return

        p = robot_map.to_map(pose[0], pose[1])
        if not self._trail or math.dist(p, self._trail[-1]) > 0.05:
            self._trail.append(p)

    def _map_key(self):
        """Everything the map picture shows; a new picture is made when it changes."""

        robot_map = self._robot_map()
        link = self.link
        key = [robot_map.stamp if robot_map else None, len(self._trail)]

        if link is not None:
            pose = link.pose()
            key += [link.connected, link.responding, link.state, link.target, link.location,
                    link.rev.get("path")]
            if pose is not None:
                key += [round(pose[0] / 20), round(pose[1] / 20), round(pose[2] / 3)]

        return tuple(key)

    def _map_step(self, ws, viewer, now):

        key = self._map_key()

        if key == viewer.last_key or now - viewer.last_sent < 1.0 / self.map_fps:
            return

        robot_map = self._robot_map()

        if robot_map is None or (robot_map.nav is None and not robot_map.size):
            self._info(ws, viewer, "no map exported yet")
        else:
            self._info(ws, viewer, "")

        viewer.last_key = key
        image = self.render_map(viewer.w, viewer.h, viewer.round)
        self._send(ws, viewer, encode_jpeg(image, self.map_quality, self.max_bytes), now)

    def font(self, size):
        if size not in self._fonts:
            self._fonts[size] = _font(size)
        return self._fonts[size]

    def render_map(self, w, h, round_screen=False):
        """The map around the robot (north up), w x h pixels, as a PIL image."""

        robot_map = self._robot_map()
        link = self.link
        pose = link.pose() if link is not None and link.connected else None
        responding = bool(link is not None and link.responding)

        # ---- view: the robot in the middle, map_span_m across the width ----
        scale = w / self.map_span_m                          # pixels per metre
        if pose is not None and robot_map is not None:
            cx, cy = robot_map.to_map(pose[0], pose[1])
        elif self._trail:
            cx, cy = self._trail[-1]
        elif robot_map is not None and robot_map.has_frame:
            cx, cy = robot_map.to_map(0, 0)                  # the homebase
        elif robot_map is not None and robot_map.size:
            cx, cy = robot_map.size[0] / 2, robot_map.size[1] / 2
        else:
            cx, cy = 0.0, 0.0

        cy_px = h * (0.55 if not round_screen else 0.5)      # a little lower: room for the status line

        def px(x, y):
            return (w / 2 + (x - cx) * scale, cy_px - (y - cy) * scale)

        # ---- background: floor plan picture ----
        if self._bg is not None:
            im, (left, bottom, right, top) = self._bg
            kx, ky = im.width / (right - left), im.height / (top - bottom)
            x0, y1 = cx - w / 2 / scale, cy + cy_px / scale
            x1, y0 = cx + w / 2 / scale, cy - (h - cy_px) / scale
            box = ((x0 - left) * kx, (top - y1) * ky, (x1 - left) * kx, (top - y0) * ky)
            view = im.transform((w, h), Image.Transform.EXTENT, box, Image.Resampling.BILINEAR,
                                fillcolor=MAP_COLORS["bg"])
        else:
            view = Image.new("RGB", (w, h), MAP_COLORS["bg"])

        draw = ImageDraw.Draw(view)
        small = self.font(max(10, h // 22))
        big = self.font(max(12, h // 16))
        to_px = (lambda p: px(*robot_map.to_map(*p))) if robot_map is not None else (lambda p: p)

        # ---- paths and locations of the exported map ----
        nav = robot_map.nav if robot_map is not None else None
        if nav:
            for e in nav["edges"]:
                draw.line([to_px(p) for p in e["pts"]], fill=MAP_COLORS["path"], width=2, joint="curve")

        # ---- trail and route ----
        if len(self._trail) > 1:
            draw.line([px(*p) for p in self._trail], fill=MAP_COLORS["trail"], width=2, joint="curve")

        route = link.route() if link is not None else []
        if len(route) > 1 and robot_map is not None:
            pts = [to_px(p) for p in route]
            draw.line(pts, fill=(255, 255, 255), width=8, joint="curve")
            draw.line(pts, fill=MAP_COLORS["route"], width=5, joint="curve")

        if nav:
            for i, n in enumerate(nav["nodes"]):
                x, y = to_px((n["x"], n["y"]))
                junction = is_junction(n["name"])
                r = 3 if junction else 6
                color = MAP_COLORS["home"] if i == 0 else MAP_COLORS["node"]
                draw.ellipse((x - r, y - r, x + r, y + r), fill=color, outline=(255, 255, 255), width=2)
                if not junction and -60 < x < w + 10 and -10 < y < h + 10:
                    draw.text((x + 8, y - 8), n["name"], fill=MAP_COLORS["text"], font=small,
                              stroke_width=2, stroke_fill=(255, 255, 255))

        target = link.target if link is not None else None
        node = robot_map.node(target) if target and robot_map is not None else None
        if node:
            x, y = to_px((node["x"], node["y"]))
            draw.ellipse((x - 12, y - 12, x + 12, y + 12), outline=MAP_COLORS["target"], width=4)

        # ---- the robot ----
        if pose is not None:
            x, y = px(cx, cy)
            t = math.radians(robot_map.heading_to_map(pose[2]) if robot_map is not None else pose[2])
            r = max(7.0, 0.15 * scale)
            color = MAP_COLORS["robot"] if responding else MAP_COLORS["robot_old"]
            draw.ellipse((x - r, y - r, x + r, y + r), fill=color, outline=(255, 255, 255), width=2)
            tip = (x + 2.2 * r * math.cos(t), y - 2.2 * r * math.sin(t))
            wing = [(x + 0.9 * r * math.cos(t + a), y - 0.9 * r * math.sin(t + a)) for a in (0.75, -0.75)]
            draw.polygon([tip] + wing, fill=color, outline=(255, 255, 255), width=2)

        # ---- status line ----
        if link is None:
            text = "no robot link"
        elif not link.connected:
            text = "robot not connected"
        elif not responding:
            text = "robot not responding"
        else:
            state = link.state or ""
            text = STATE_TEXT.get(state, state.title())
            if target and state in ("FOLLOW", "ALIGN", "OVERRIDE"):
                text += f" to {target}"
            elif link.location:
                text += f" at {link.location}"

        bar_y = h * 0.12 if round_screen else 0
        tw = draw.textlength(text, font=big)
        th = big.size + 8 if hasattr(big, "size") else 20
        draw.rounded_rectangle(((w - tw) / 2 - 10, bar_y + 4, (w + tw) / 2 + 10, bar_y + 4 + th), radius=th // 2,
                               fill=(0, 0, 0))
        draw.text((w / 2, bar_y + 4 + th / 2), text, fill=(255, 255, 255), font=big, anchor="mm")

        return view

