"""
Test of the link to the real robot's Raspberry Pi (robofriend/robot_pi.py):
face, ears and sounds for the mood, the obstacle horn, "look up" / "look
down", camera pictures from the robot and the Live view tab. A fake Pi
(its web server and mjpg-streamer) runs in this script; no hardware, no
speech models, no Ollama are needed:

    python robot_pi_test.py

The Live view tab is only tried when a display is available.
"""

import io
import json
import os
import sys
import threading
import time
import types
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

for name in ("ollama", "scipy", "scipy.signal"):     # not used here
    if name not in sys.modules:
        try:
            __import__(name)
        except ImportError:
            module = types.ModuleType(name)
            sys.modules[name] = module
            if name == "scipy.signal":
                sys.modules["scipy"].signal = module

from robofriend import settings as S
from robofriend.camera import RobotCamera
from robofriend.personality import Personality
from robofriend.robot_pi import MjpegReader, RobotPi
from robofriend.text_utils import matches_pattern

fails = 0


def check(ok, what):
    global fails
    print(("PASS  " if ok else "FAIL  ") + what)
    if not ok:
        fails += 1


def wait_for(condition, seconds=5.0):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.02)
    return condition()


def make_jpeg(color):
    from PIL import Image
    out = io.BytesIO()
    Image.new("RGB", (320, 240), color).save(out, "JPEG")
    return out.getvalue()


# ============================================================
# Fake Pi: Flask API (8765) and mjpg-streamer (8080)
# ============================================================

class FakePi:

    def __init__(self):
        self.posts = []
        self.camera_pos = 140
        self.frames = [make_jpeg((200, 30, 30)), make_jpeg((30, 200, 30))]
        self.lock = threading.Lock()
        fake = self

        class Api(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def _answer(self, body, ctype="text/plain"):
                data = body if isinstance(body, bytes) else body.encode()
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                if self.path == "/get/status":
                    self._answer(json.dumps({"batVolt": 12.4, "batPercent": 54, "irLeft": 100, "irMiddle": 200,
                                             "irRight": 90, "cameraPos": fake.camera_pos, "cameraMin": 10,
                                             "cameraMax": 150, "earColor": [0, 10, 10]}))
                elif self.path == "/sound/get/random":
                    self._answer(json.dumps(["horn.wav", "burp.wav", "notes.txt"]))
                else:
                    self.send_error(404)

            def do_POST(self):
                with fake.lock:
                    fake.posts.append(self.path)
                if self.path.startswith("/camera/change/"):
                    step = int(self.path.rsplit("/", 1)[1])
                    fake.camera_pos = max(10, min(150, fake.camera_pos + step))
                self._answer("OK")

        class Stream(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.path == "/?action=snapshot":
                    data = fake.frames[0]
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                    return
                if self.path != "/?action=stream":
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace;boundary=boundarydonotcross")
                self.end_headers()
                try:
                    i = 0
                    while fake.streaming:
                        data = fake.frames[i % 2]
                        self.wfile.write(b"--boundarydonotcross\r\nContent-Type: image/jpeg\r\n"
                                         + f"Content-Length: {len(data)}\r\n\r\n".encode() + data + b"\r\n")
                        self.wfile.flush()
                        i += 1
                        time.sleep(0.05)
                except OSError:
                    pass

        self.streaming = True
        self.api = ThreadingHTTPServer(("127.0.0.1", 0), Api)
        self.stream = ThreadingHTTPServer(("127.0.0.1", 0), Stream)
        self.api.daemon_threads = self.stream.daemon_threads = True
        for server in (self.api, self.stream):
            threading.Thread(target=server.serve_forever, daemon=True).start()

    @property
    def ports(self):
        return self.api.server_address[1], self.stream.server_address[1]

    def posted(self):
        with self.lock:
            return list(self.posts)

    def clear(self):
        with self.lock:
            self.posts.clear()

    def close(self):
        self.streaming = False
        for server in (self.api, self.stream):
            server.shutdown()
            server.server_close()


class FakeWebcam:
    index = 0

    def __init__(self):
        self.count = 0

    def capture(self):
        self.count += 1
        return b"webcam"


class FakeLink:
    """The PathFollower link: only what the assistant reads (its events)."""

    def __init__(self):
        self.events = []
        self.responding = False
        self.connected = False

    def last_event_seq(self):
        return self.events[-1][0] if self.events else -1

    def events_after(self, seq):
        return [e for e in self.events if e[0] > seq]

    def add(self, data):
        self.events.append((len(self.events) + 1, data, json.dumps(data)))


class FakeBrain:

    def __init__(self):
        self.robot_skill = None
        self.history = []
        self.notes = []
        self.reply = "OK."
        self.tone = "neutral"

    def ask(self, text, lang, speaker=None, image=None, reference_photos=None, note=None):
        from robofriend.llm import Answer
        self.notes.append((note, image))
        return Answer(tone=self.tone, reply=self.reply, actions=[])

    def add_exchange(self, user_text, reply, had_image=False):
        self.history += [{"role": "user", "content": user_text}, {"role": "assistant", "content": reply}]

    def clear_history(self):
        self.history = []

    def summarize(self, person, messages):
        return None


def main():

    fake = FakePi()
    api_port, stream_port = fake.ports

    # ---- phrases ----
    up, down = S.ROBOT_LOOK_UP_PATTERNS, S.ROBOT_LOOK_DOWN_PATTERNS
    for text in ("Look up!", "Can you look up please?", "tilt your camera up", "Schau mal nach oben", "Kopf hoch",
                 "guck hoch"):
        check(matches_pattern(text, up) and not matches_pattern(text, down), f"'{text}' tilts up")
    for text in ("look down", "Please look down a bit.", "lower your head", "schau nach unten", "guck runter"):
        check(matches_pattern(text, down) and not matches_pattern(text, up), f"'{text}' tilts down")
    for text in ("look up the weather in Vienna", "can you look up what a robot is", "don't look down on me",
                 "what do you see", "look at this"):
        check(not matches_pattern(text, up) and not matches_pattern(text, down), f"'{text}' does not tilt")

    # ---- the link to the Pi ----
    pi = RobotPi("127.0.0.1", api_port, stream_port, poll_seconds=0.2, timeout=1.0)
    check(not pi.online and not pi.show_mood("happy"), "before the first answer the robot is offline; nothing is sent")
    pi.mood = "grumpy"
    pi.start()
    check(wait_for(lambda: pi.online), "the robot comes online")
    check(wait_for(lambda: "/ear/color/255/0/0" in fake.posted()) and "/face/set/-46/-40/-10" in fake.posted(),
          "coming online, the robot shows the current mood (grumpy: angry face, red ears)")
    check(pi.status.get("batPercent") == 54 and pi.camera_pos == 140, "the status (battery, camera tilt) is read")

    fake.clear()
    pi.show_mood("neutral")
    check(wait_for(lambda: len(fake.posted()) == 2) and fake.posted() == ["/face/set/0/0/20", "/ear/color/0/255/255"],
          "neutral: neutral face, cyan ears")
    fake.clear()
    pi.show_mood("happy")
    check(wait_for(lambda: len(fake.posted()) == 2) and fake.posted() == ["/face/set/9/-47/80", "/ear/color/255/110/0"],
          "happy: smiling face, orange ears")

    fake.clear()
    pi.play_event("obstacle")
    pi.play_event("happy")
    pi.play_event("grumpy")
    check(wait_for(lambda: len(fake.posted()) == 3), "three sounds are sent")
    posts = fake.posted()
    check(posts[0] == "/sound/play/data/random/horn.wav" and posts[1] == "/sound/play/data/mood/happy.wav"
          and posts[2] in ("/sound/play/data/random/burp.wav", "/sound/play/data/random/fart.wav"),
          f"horn, giggle, burp or fart: {posts}")
    check(pi.sounds() == ["burp.wav", "horn.wav"], "the sound list holds only .wav files")

    fake.clear()
    sent, old, new = pi.tilt(+30)
    check(sent and (old, new) == (140, 150), "look up near the top: the camera goes to the end (150)")
    check(wait_for(lambda: fake.posted() == ["/camera/change/30"]), "... with one command")
    sent, old, new = pi.tilt(+30)
    time.sleep(0.2)
    check(old == new == 150 and fake.posted() == ["/camera/change/30"], "at the end nothing more is sent")
    sent, old, new = pi.tilt(-30)
    check(sent and new == 120, "look down")

    snap = pi.snapshot()
    check(snap is not None and snap[:2] == b"\xff\xd8", "a snapshot is a JPEG")

    # ---- live stream ----
    reader = MjpegReader(lambda: pi.stream_url)
    reader.start()
    check(wait_for(lambda: reader.count >= 5), f"the live stream delivers frames ({reader.count})")
    count, frame = reader.latest()
    check(frame in fake.frames, "a frame is a whole JPEG of the stream")
    reader.stop()
    reader.start()
    reader.stop()
    time.sleep(0.3)
    stopped = reader.count
    time.sleep(0.4)
    check(reader.count == stopped, "stopped (also after a quick restart), no more frames are read")

    # ---- camera pictures for questions ----
    webcam = FakeWebcam()
    camera = RobotCamera(pi, webcam)
    check(camera.source == "robot" and camera.capture()[:2] == b"\xff\xd8" and webcam.count == 0,
          "while the robot is online, pictures come from its camera")
    camera.use_robot = False
    check(camera.capture() == b"webcam", "switched off in the window: the webcam")
    camera.use_robot = True

    # ---- assistant: mood, sounds, obstacle horn, look up / down ----
    from robofriend.assistant import Assistant

    personality = Personality(S.PERSONALITY_FILE)
    link = FakeLink()
    brain = FakeBrain()
    fake.clear()
    assistant = Assistant(brain, personality, None, None, tts=None, mute=True, robot=link, pi=pi, camera=camera)
    check(wait_for(lambda: len(fake.posted()) == 2) and fake.posted()[0] == "/face/set/0/0/20",
          "at start the robot shows the assistant's mood")

    fake.clear()
    brain.tone = "kind"
    assistant.handle_text("thank you, you are great", "en")
    check(personality.mood == "happy", "a kind message makes the robot happy")
    check(wait_for(lambda: "/sound/play/data/mood/happy.wav" in fake.posted())
          and "/ear/color/255/110/0" in fake.posted(), "... it giggles and its ears turn orange")
    fake.clear()
    assistant.handle_text("thanks again", "en")
    check(wait_for(lambda: "/sound/play/data/mood/happy.wav" in fake.posted()), "still happy: another kind message, another giggle")

    fake.clear()
    brain.tone = "rude"
    assistant.handle_text("you stupid tin can", "en")
    check(personality.mood == "neutral", "rude: back to neutral")
    time.sleep(0.3)
    check(not any("/sound/" in p for p in fake.posted()), "... no sound on the way to neutral")
    fake.clear()
    assistant.handle_text("useless junk", "en")
    check(personality.mood == "grumpy" and wait_for(lambda: any(
        p in fake.posted() for p in ("/sound/play/data/random/burp.wav", "/sound/play/data/random/fart.wav")))
        and "/ear/color/255/0/0" in fake.posted(), "rude again: grumpy, burp or fart, red ears")

    fake.clear()
    assistant.set_mood("happy")
    check(wait_for(lambda: "/sound/play/data/mood/happy.wav" in fake.posted()), "set to happy in the window: giggle")

    fake.clear()
    link.add({"event": "goto", "len_mm": 1000})
    link.add({"event": "waiting", "reason": "obstacle", "tof_mm": 250})
    assistant.tick()
    link.add({"event": "manual_blocked", "reason": "obstacle"})
    assistant.tick()
    check(wait_for(lambda: fake.posted().count("/sound/play/data/random/horn.wav") == 1),
          "an obstacle in the way: the horn (once within a few seconds)")
    assistant._horn_time = 0
    link.add({"event": "manual_blocked", "reason": "cliff"})
    assistant.tick()
    time.sleep(0.3)
    check(fake.posted().count("/sound/play/data/random/horn.wav") == 1, "an edge is not an obstacle: no horn")

    link.add({"event": "waiting", "reason": "door", "door": 0, "tof_mm": 1200})
    assistant.tick()
    time.sleep(0.3)
    check(fake.posted().count("/sound/play/data/random/horn.wav") == 1, "a closed door: no horn (the robot asks for help)")

    brain.tone = "neutral"
    brain.notes.clear()
    fake.camera_pos = 100
    wait_for(lambda: pi.camera_pos == 100)
    fake.clear()
    assistant.handle_text("look up", "en")
    note, image = brain.notes[-1]
    check(note and "just tilted your camera up" in note and image is None, "'look up': the model is told the camera moved up")
    check(wait_for(lambda: "/camera/change/30" in fake.posted()), "... and the camera tilts up")
    assistant.handle_text("schau nach unten und sag was du siehst", "de")
    note, image = brain.notes[-1]
    check(note and "tilted your camera down" in note and image is not None and image[:2] == b"\xff\xd8",
          "'look down and tell me what you see': tilted, then a picture from the robot")
    check(all("System note" not in m["content"] for m in brain.history), "... (no system notes in the history)")

    # ---- Live view tab ----
    if os.environ.get("DISPLAY") or sys.platform == "win32":
        import tkinter as tk
        from tkinter import ttk
        from robofriend.live_tab import LiveTab

        root = tk.Tk()
        root.geometry("1000x700")
        tabs = ttk.Notebook(root)
        tabs.pack(fill="both", expand=True)
        tabs.add(ttk.Frame(tabs), text="Conversation")
        live = LiveTab(tabs, root, assistant, pi, None)

        def pump(seconds, until=None):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                root.update()
                if until and until():
                    return True
                time.sleep(0.02)
            return until() if until else True

        check(pump(3, lambda: live.shown), "online: the Live view tab is shown")
        tabs.select(live.tab)
        check(pump(5, lambda: live.photo is not None), "selected, it shows the live camera picture")
        check(live.mood_var.get() == personality.mood, "it shows the mood")
        fake.clear()
        live._drive_start("8")
        pump(0.5)
        live._drive_stop()
        pump(0.3)
        posts = fake.posted()
        check(posts and posts[0] == "/move/flex/255/255/50" and posts[-1] == "/move/stop",
              f"without the PathFollower it drives through the Pi ({len(posts)} commands)")
        tabs.select(0)
        check(pump(1, lambda: not live.stream.running), "another tab selected: the stream stops")

        pi.set_host("127.0.0.2")                        # nobody answers there
        check(pump(5, lambda: not pi.online and not live.shown), "the robot goes offline: the tab is hidden")
        check(camera.source == "webcam" and camera.capture() == b"webcam", "offline, pictures come from the webcam")
        root.destroy()
    else:
        print("SKIP  Live view tab (no display)")
        pi.set_host("127.0.0.2")
        check(wait_for(lambda: not pi.online), "the robot goes offline")
        check(camera.source == "webcam" and camera.capture() == b"webcam", "offline, pictures come from the webcam")

    pi.stop()
    fake.close()

    print("FAILED" if fails else "all tests passed")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
