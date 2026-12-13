"""
Test of the camera and map pictures for the push-to-talk boxes
(robofriend/box_view.py with the server of remote_audio.py). A fake
mjpg-streamer, a fake robot and a WebSocket client in the role of the box
run in this script; no hardware, no speech models are needed:

    python box_view_test.py

Checked: pictures only while the camera / map is shown, the size the box
asked for, the next picture only after "view_ack", map pictures only when
the robot moved, the stream is only read while somebody looks at it, and
reply audio never lands between the pieces of a picture.
"""

import asyncio
import io
import json
import socket
import sys
import threading
import time
import types
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

for name in ("scipy", "scipy.signal"):          # only needed for resampling, not here
    if name not in sys.modules:
        try:
            __import__(name)
        except ImportError:
            module = types.ModuleType(name)
            sys.modules[name] = module
            if name == "scipy.signal":
                sys.modules["scipy"].signal = module

import numpy as np
from PIL import Image
from websockets.asyncio.client import connect

from robofriend import settings as S
from robofriend.box_view import DeviceViews
from robofriend.remote_audio import RemoteAudioServer
from robofriend.robot_map import RobotMap

fails = 0


def check(ok, what):
    global fails
    print(("PASS  " if ok else "FAIL  ") + what)
    if not ok:
        fails += 1


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


# ------------------------------------------------------------
# Fake mjpg-streamer (640x480, 20 fps) and fake Pi
# ------------------------------------------------------------

class FakeStream:

    def __init__(self):
        self.clients = 0                 # open stream connections
        frames = []
        for color in ((200, 30, 30), (30, 200, 30), (30, 30, 200)):
            out = io.BytesIO()
            Image.new("RGB", (640, 480), color).save(out, "JPEG")
            frames.append(out.getvalue())
        fake = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace;boundary=frame")
                self.end_headers()
                fake.clients += 1
                try:
                    i = 0
                    while True:
                        jpeg = frames[i % len(frames)]
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                                         % len(jpeg) + jpeg + b"\r\n")
                        i += 1
                        time.sleep(0.05)
                except OSError:
                    pass
                finally:
                    fake.clients -= 1

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.url = "http://127.0.0.1:%d/?action=stream" % self.server.server_address[1]


class FakePi:
    online = True

    def __init__(self, url):
        self.stream_url = url


class FakeLink:
    """What box_view uses of robot_link.RobotLink."""

    connected = True
    responding = True
    state = "FOLLOW"
    location = None

    def __init__(self, robot_map):
        nodes = robot_map.nav["nodes"]
        self.edge = robot_map.nav["edges"][0]["pts"]
        self.target = nodes[1]["name"]
        self.rev = {"path": 1}
        self.x, self.y, self.th = self.edge[0][0], self.edge[0][1], 0.0

    def pose(self):
        return (self.x, self.y, self.th)

    def route(self):
        return list(self.edge)


# ------------------------------------------------------------
# The box
# ------------------------------------------------------------

class Box:

    def __init__(self, ws):
        self.ws = ws
        self.frames = []                 # (header, jpeg, time)
        self.infos = []
        self.audio = 0
        self.order_ok = True             # nothing between a frame header and its pieces
        self._task = asyncio.create_task(self._read())

    async def _read(self):
        expected, data, header = 0, b"", None
        async for message in self.ws:
            if isinstance(message, bytes):
                if expected:
                    data += message
                    if len(data) >= expected:
                        self.frames.append((header, data, time.monotonic()))
                        expected, data = 0, b""
                else:
                    self.audio += len(message)
                continue
            msg = json.loads(message)
            if expected:
                self.order_ok = False    # a text message inside a picture
            if msg["type"] == "frame":
                header, expected, data = msg, msg["bytes"], b""
            elif msg["type"] == "view_info":
                self.infos.append(msg)

    async def send(self, msg):
        await self.ws.send(json.dumps(msg))

    async def wait_frames(self, n, seconds=5.0):
        deadline = time.monotonic() + seconds
        while len(self.frames) < n and time.monotonic() < deadline:
            await asyncio.sleep(0.02)
        return len(self.frames) >= n


async def run(port, views, stream, link):

    async with connect(f"ws://127.0.0.1:{port}") as ws:

        await ws.send(json.dumps({"type": "hello", "role": "ptt", "name": "test-box"}))
        box = Box(ws)
        await asyncio.sleep(0.3)

        # ---- eyes: nothing ----
        check(not box.frames and stream.clients == 0, "eyes shown: no pictures, the camera stream is not read")

        # ---- camera ----
        await box.send({"type": "view", "screen": "camera", "w": 320, "h": 240})
        check(await box.wait_frames(1), "camera shown: a picture arrives")
        header, jpeg, _ = box.frames[0]
        im = Image.open(io.BytesIO(jpeg))
        check(header["screen"] == "camera" and im.size == (320, 240), f"a JPEG in the screen size ({im.size})")
        check(len(jpeg) == header["bytes"] and len(jpeg) < 20000, f"small enough ({len(jpeg)} bytes)")
        check(stream.clients == 1, "the camera stream is read")

        await asyncio.sleep(1.0)
        check(len(box.frames) == 1, "no second picture without view_ack")

        t0 = time.monotonic()
        for _ in range(8):
            await box.send({"type": "view_ack"})
            await box.wait_frames(len(box.frames) + 1)
        rate = 8 / (time.monotonic() - t0)
        check(len(box.frames) == 9, "each view_ack brings the next picture")
        check(rate <= S.BOX_VIEW_CAMERA_FPS * 1.3, f"not faster than BOX_VIEW_CAMERA_FPS ({rate:.1f}/s)")

        # reply audio while pictures are sent: never between the pieces of a picture
        server = views.server
        client = next(iter(server._clients))
        audio = np.zeros(16000 * 2, dtype=np.float32)
        future = server.send_audio(audio, 16000, [client])
        for _ in range(10):
            await box.send({"type": "view_ack"})
            await box.wait_frames(len(box.frames) + 1)
        await asyncio.wrap_future(future)
        check(box.audio == 2 * 16000 * 2, f"the reply audio arrived complete ({box.audio} bytes)")
        check(box.order_ok, "pictures and reply audio do not mix")

        # round screen of the VoCat
        await box.send({"type": "view", "screen": "camera", "w": 360, "h": 360, "round": True})
        n = len(box.frames)
        check(await box.wait_frames(n + 1), "a new view: a picture at once")
        check(Image.open(io.BytesIO(box.frames[-1][1])).size == (360, 360), "in the new size (360x360)")

        # ---- map ----
        await box.send({"type": "view", "screen": "map", "w": 320, "h": 240})
        n = len(box.frames)
        check(await box.wait_frames(n + 1), "map shown: a picture arrives")
        check(box.frames[-1][0]["screen"] == "map", "it is the map")
        await asyncio.sleep(0.5)
        check(stream.clients == 0, "map shown: the camera stream is not read any more")

        await box.send({"type": "view_ack"})
        await asyncio.sleep(1.0)
        check(len(box.frames) == n + 1, "robot stands still: no new map picture")

        link.x += 300                              # the robot moved 30 cm
        check(await box.wait_frames(n + 2, 2.0), "robot moved: a new map picture")

        link.th += 1                               # turning by 1 degree: too little to show
        await box.send({"type": "view_ack"})
        await asyncio.sleep(0.8)
        check(len(box.frames) == n + 2, "a tiny change: no new picture")

        # ---- back to the eyes ----
        await box.send({"type": "view", "screen": "none"})
        await box.send({"type": "view_ack"})
        link.x += 300
        await asyncio.sleep(1.0)
        check(len(box.frames) == n + 2, "eyes shown again: no pictures")

        # ---- camera watched for a moment, so that frames arrive which the box never gets ----
        await box.send({"type": "view", "screen": "camera", "w": 320, "h": 240})
        await box.wait_frames(n + 3)
        await asyncio.sleep(0.5)
        await box.send({"type": "view", "screen": "none"})
        await asyncio.sleep(0.5)
        n = len(box.frames)

        # ---- camera offline ----
        views.pi.online = False
        stream.server.shutdown()
        stream.server.server_close()
        await box.send({"type": "view", "screen": "camera", "w": 320, "h": 240})
        await asyncio.sleep(1.0)
        check(any(i["text"] == "robot camera offline" for i in box.infos),
              f"camera offline: the box is told why ({[i['text'] for i in box.infos]})")
        check(len(box.frames) == n, "camera offline: no old picture is shown as if it were live")


def main():

    robot_map = RobotMap(S.ROBOT_FLOORPLAN_DIR)
    if robot_map.nav is None:
        print("SKIP  no exported map in", S.ROBOT_FLOORPLAN_DIR)
        return 0

    port = free_port()
    server = RemoteAudioServer(host="127.0.0.1", port=port)
    stream = FakeStream()
    link = FakeLink(robot_map)
    views = DeviceViews(server, pi=FakePi(stream.url), link=link, floorplan_dir=S.ROBOT_FLOORPLAN_DIR,
                        camera_fps=S.BOX_VIEW_CAMERA_FPS)
    server.start()
    views.start()

    asyncio.run(run(port, views, stream, link))
    views.stop()

    print("\nAll tests passed." if not fails else f"\n{fails} test(s) FAILED.")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
