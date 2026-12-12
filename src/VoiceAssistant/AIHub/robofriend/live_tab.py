"""
Live view tab of the window: the real robot's camera and its Raspberry Pi.

    left   live camera picture (mjpg-streamer), camera tilt
    right  mood (face and ears follow it), ear colour, sounds,
           driving by hand, STOP, battery and IR sensors

The tab is only shown while the Pi answers (robot_pi.RobotPi.online).
Driving goes through the PathFollower (robot_link.RobotLink: it stops in
front of obstacles) while it is connected, otherwise straight to the
Teensy through the Pi's web server.
"""

import base64
import io
import tkinter as tk
from tkinter import colorchooser, ttk

from . import settings as S
from .personality import MOODS
from .robot_pi import MjpegReader
from .robot_tab import _ScrollPage

try:
    from PIL import Image
except ImportError:                      # cv2 is used instead
    Image = None
try:
    from PIL import ImageTk              # fastest; some Linux packages leave it out
except ImportError:
    ImageTk = None

MOOD_COLORS = {"grumpy": "#0e93b8", "neutral": "#4a78c8", "happy": "#d0409a"}

# manual driving: key -> wheel speeds for the Teensy (when the PathFollower is not connected)
PI_DRIVE = {"8": (255, 255), "2": (-255, -255), "4": (-128, 128), "6": (128, -128),
            "7": (0, 128), "9": (128, 0)}
PI_DRIVE_DURATION = 50                   # Teensy control steps per command, repeated while held
PI_DRIVE_REPEAT_MS = 400
LINK_DRIVE_REPEAT_MS = 200               # the PathFollower stops 0.7 s after the last key

DRIVE_KEYS = {"Up": "8", "Down": "2", "Left": "4", "Right": "6",
              "KP_Up": "8", "KP_Down": "2", "KP_Left": "4", "KP_Right": "6", "KP_Home": "7", "KP_Prior": "9",
              "KP_8": "8", "KP_2": "2", "KP_4": "4", "KP_6": "6", "KP_7": "7", "KP_9": "9"}


_reported = set()


def _jpeg_to_photo(data, width, height):
    """JPEG bytes -> PhotoImage that fits into width x height (aspect kept), or None."""

    try:
        if Image is not None:
            image = Image.open(io.BytesIO(data))
            scale = min(width / image.width, height / image.height)
            size = (max(1, int(image.width * scale)), max(1, int(image.height * scale)))
            image = image.resize(size, Image.BILINEAR)
            if ImageTk is not None:
                return ImageTk.PhotoImage(image)
            out = io.BytesIO()
            image.save(out, "PPM")                       # Tk reads PPM without any library
            return tk.PhotoImage(data=out.getvalue())

        import cv2
        import numpy as np

        image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return None
        h, w = image.shape[:2]
        scale = min(width / w, height / h)
        image = cv2.resize(image, (max(1, int(w * scale)), max(1, int(h * scale))),
                           interpolation=cv2.INTER_LINEAR)
        ok, png = cv2.imencode(".png", image)
        return tk.PhotoImage(data=base64.b64encode(png.tobytes())) if ok else None

    except Exception as error:  # noqa: BLE001
        if repr(error) not in _reported:                 # once, not 15 times a second
            _reported.add(repr(error))
            print("[LIVE VIEW] Cannot show the picture:", repr(error))
        return None


class LiveTab:

    def __init__(self, notebook, root, assistant, pi, link=None):
        """
        notebook:  ttk.Notebook the tab is added to (hidden while the robot is offline)
        assistant: assistant.Assistant (the mood is set through it, so face, ears and model agree)
        pi:        robot_pi.RobotPi
        link:      robot_link.RobotLink or None (driving through the PathFollower)
        """

        self.root = root
        self.notebook = notebook
        self.assistant = assistant
        self.pi = pi
        self.link = link
        self.stream = MjpegReader(lambda: pi.stream_url)

        self.shown = False                   # the tab is in the notebook (robot online)
        self.pi_rev = -1
        self.frame_count = -1
        self.photo = None
        self.drive_key = None
        self.drive_job = None
        self.drive_via = None                # "link" or "pi": how the current drive is sent
        self.key_stop_job = None

        self.tab = ttk.Frame(notebook)
        notebook.add(self.tab, text="Live view")
        notebook.hide(self.tab)

        self._build_top()
        body = ttk.PanedWindow(self.tab, orient="horizontal")
        body.pack(fill="both", expand=True, padx=4, pady=2)
        left = ttk.Frame(body)
        body.add(left, weight=1)
        side = _ScrollPage(body)
        body.add(side, weight=0)

        self._build_camera(left)
        self._build_side(side.inner)
        side.inner.update_idletasks()
        side.canvas.configure(width=side.inner.winfo_reqwidth())      # as wide as its content, no wider

        self.root.after(500, self._tick)

    # ============================================================
    # Layout
    # ============================================================

    def _build_top(self):

        bar = ttk.Frame(self.tab, padding=(6, 5))
        bar.pack(fill="x")

        self.conn_label = tk.Label(bar, text="Robot offline", fg="white", bg="#888888",
                                   font=("Segoe UI", 10, "bold"), padx=10, pady=3)
        self.conn_label.pack(side="left")
        self.info_label = ttk.Label(bar, text="", font=("Segoe UI", 10))
        self.info_label.pack(side="left", padx=8)

        tk.Button(bar, text="STOP", fg="white", bg="#c62828", activebackground="#e53935",
                  activeforeground="white", font=("Segoe UI", 12, "bold"), width=9,
                  command=self.stop).pack(side="right")

    def _build_camera(self, parent):

        self.image_label = tk.Label(parent, bg="#202020", fg="#bbbbbb", text="Waiting for the camera...",
                                    takefocus=1, highlightthickness=1, highlightbackground="#aaaaaa")
        self.image_label.pack(fill="both", expand=True)
        self.image_label.bind("<ButtonPress-1>", lambda e: self.image_label.focus_set())
        self.image_label.bind("<KeyPress>", self._on_key)
        self.image_label.bind("<KeyRelease>", self._on_key_release)
        self.image_label.bind("<Escape>", lambda e: self.stop())

        row = ttk.Frame(parent)
        row.pack(fill="x", pady=(4, 0))
        ttk.Label(row, text="Camera:").pack(side="left")
        ttk.Button(row, text="▲ Look up", command=lambda: self._tilt(+1)).pack(side="left", padx=(6, 2))
        ttk.Button(row, text="▼ Look down", command=lambda: self._tilt(-1)).pack(side="left", padx=2)
        self.tilt_label = ttk.Label(row, text="", foreground="#555")
        self.tilt_label.pack(side="left", padx=8)
        self.stream_label = ttk.Label(row, text="", foreground="#777")
        self.stream_label.pack(side="right")
        ttk.Label(parent, text="Click the picture, then drive with the arrow keys (Esc = stop).",
                  foreground="#777").pack(anchor="w")

    def _build_side(self, page):

        wrap = 260

        # ---- mood ----
        f = ttk.LabelFrame(page, text="Mood (face and ears)", padding=6)
        f.pack(fill="x")
        self.mood_var = tk.StringVar(value=self.assistant.personality.mood)
        row = ttk.Frame(f)
        row.pack(anchor="w")
        for mood in MOODS:
            tk.Radiobutton(row, text=mood, value=mood, variable=self.mood_var, indicatoron=False,
                           width=8, pady=3, selectcolor=MOOD_COLORS[mood],
                           command=lambda: self.assistant.set_mood(self.mood_var.get())).pack(side="left", padx=2)

        # ---- ears ----
        f = ttk.LabelFrame(page, text="Ear colour", padding=6)
        f.pack(fill="x", pady=(8, 0))
        self.ear_swatch = tk.Label(f, text="", width=6, bg="#888888", relief="groove")
        self.ear_swatch.pack(side="left")
        ttk.Button(f, text="Choose...", command=self._choose_ears).pack(side="left", padx=6)
        ttk.Button(f, text="Mood colour", command=lambda: self.pi.show_mood(self.assistant.personality.mood)).pack(
            side="left")

        # ---- sounds ----
        f = ttk.LabelFrame(page, text="Sounds", padding=6)
        f.pack(fill="x", pady=(8, 0))
        quick = ttk.Frame(f)
        quick.pack(fill="x")
        for text, kind in (("Horn", "obstacle"), ("Giggle", "happy"), ("Burp / fart", "grumpy")):
            ttk.Button(quick, text=text, command=lambda k=kind: self.pi.play_event(k)).pack(side="left", padx=(0, 4))
        row = ttk.Frame(f)
        row.pack(fill="x", pady=(6, 0))
        self.sound_var = tk.StringVar()
        self.sound_box = ttk.Combobox(row, textvariable=self.sound_var, state="readonly", width=18,
                                      postcommand=self._fill_sounds)
        self.sound_box.pack(side="left", fill="x", expand=True)
        ttk.Button(row, text="Play", width=6, command=self._play_selected).pack(side="left", padx=(4, 0))

        # ---- driving by hand ----
        f = ttk.LabelFrame(page, text="Drive by hand", padding=6)
        f.pack(fill="x", pady=(8, 0))
        pad = ttk.Frame(f)
        pad.pack()
        for text, key, r, c in (("↖", "7", 0, 0), ("↑", "8", 0, 1), ("↗", "9", 0, 2),
                                ("↺", "4", 1, 0), ("■", "5", 1, 1), ("↻", "6", 1, 2),
                                ("↓", "2", 2, 1)):
            b = tk.Button(pad, text=text, width=4, height=1, font=("Segoe UI", 14), bg="#eceff1")
            b.grid(row=r, column=c, padx=2, pady=2)
            if key == "5":
                b.configure(command=self._drive_stop)
            else:
                b.bind("<ButtonPress-1>", lambda e, k=key: self._drive_start(k))
                b.bind("<ButtonRelease-1>", lambda e: self._drive_stop())
        self.drive_hint = ttk.Label(f, text="", foreground="#777", wraplength=wrap, justify="left")
        self.drive_hint.pack(anchor="w", pady=(4, 0))

        # ---- sensors ----
        f = ttk.LabelFrame(page, text="Robot", padding=6)
        f.pack(fill="x", pady=(8, 0))
        self.sensor_label = ttk.Label(f, text="", justify="left", wraplength=wrap)
        self.sensor_label.pack(anchor="w")

    # ============================================================
    # Actions
    # ============================================================

    def _tilt(self, direction):
        step = abs(S.ROBOT_PI_TILT_STEP) * direction
        self.pi.tilt(step)
        self._update_labels()

    def _choose_ears(self):
        start = "#%02x%02x%02x" % (self.pi.ear_color or (0, 255, 255))
        rgb, _ = colorchooser.askcolor(color=start, parent=self.root, title="Ear colour")
        if rgb:
            self.pi.set_ears(*rgb)

    def _fill_sounds(self):
        self.sound_box.configure(values=self.pi.sounds())

    def _play_selected(self):
        name = self.sound_var.get()
        if name:
            self.pi.play_sound("random/" + name)

    def stop(self):
        self._drive_cancel()
        if self.link is not None and self.link.connected:
            self.link.stop()
        self.pi.move_stop()

    # ---- driving: repeated while held; the robot stops by itself when the repeats end ----

    def _via(self):
        return "link" if self.link is not None and self.link.responding else "pi"

    def _drive_start(self, key):
        self._drive_cancel()
        self.drive_key = key
        self.drive_via = self._via()
        self._drive_repeat()

    def _drive_repeat(self):
        if self.drive_key is None:
            return
        if self.drive_via == "link":
            self.link.key(self.drive_key)
            delay = LINK_DRIVE_REPEAT_MS
        else:
            left, right = PI_DRIVE[self.drive_key]
            self.pi.move(left, right, PI_DRIVE_DURATION)
            delay = PI_DRIVE_REPEAT_MS
        self.drive_job = self.root.after(delay, self._drive_repeat)

    def _drive_cancel(self):
        if self.drive_job:
            self.root.after_cancel(self.drive_job)
        self.drive_job = None
        self.drive_key = None

    def _drive_stop(self):
        via = self.drive_via or self._via()
        self._drive_cancel()
        if via == "link":
            self.link.key("5")
        else:
            self.pi.move_stop()

    def _on_key(self, event):
        key = DRIVE_KEYS.get(event.keysym)
        if key is None:
            return None
        if self.key_stop_job:                                # key repeat: release + press
            self.root.after_cancel(self.key_stop_job)
            self.key_stop_job = None
        if self.drive_key != key:
            self._drive_start(key)
        return "break"

    def _on_key_release(self, event):
        if DRIVE_KEYS.get(event.keysym) is None:
            return
        if self.key_stop_job:
            self.root.after_cancel(self.key_stop_job)
        self.key_stop_job = self.root.after(120, self._key_stop)

    def _key_stop(self):
        self.key_stop_job = None
        self._drive_stop()

    # ============================================================
    # Refresh
    # ============================================================

    def _selected(self):
        try:
            return self.shown and self.notebook.select() == str(self.tab)
        except tk.TclError:
            return False

    def _show(self, online):

        if online and not self.shown:
            self.notebook.add(self.tab)                      # a hidden tab comes back at its place
            self.shown = True
        elif not online and self.shown:
            self._drive_cancel()
            self.notebook.hide(self.tab)
            self.shown = False

    def _tick(self):

        try:
            self._refresh()
        except tk.TclError:
            return                                           # window closed
        except Exception as error:  # noqa: BLE001
            print("[LIVE VIEW] Refresh failed:", repr(error))
        self.root.after(60, self._tick)

    def _refresh(self):

        pi = self.pi

        if pi.rev != self.pi_rev:
            self.pi_rev = pi.rev
            self._show(pi.online)
            self._update_labels()

        # the stream only runs while the tab is looked at
        if self._selected() and pi.online:
            if not self.stream.running:
                self.frame_count = -1
                self.stream.start()
            count, frame = self.stream.latest()
            if frame is not None and count != self.frame_count:
                self.frame_count = count
                w = max(80, self.image_label.winfo_width() - 4)
                h = max(60, self.image_label.winfo_height() - 4)
                photo = _jpeg_to_photo(frame, w, h)
                if photo is not None:
                    self.photo = photo
                    self.image_label.configure(image=photo, text="")
            self.stream_label.configure(text=f"camera: {self.stream.error}" if self.stream.error else "")
        elif self.stream.running:
            self.stream.stop()

        mood = self.assistant.personality.mood
        if self.mood_var.get() != mood:
            self.mood_var.set(mood)

        ears = pi.ear_color
        self.ear_swatch.configure(bg="#%02x%02x%02x" % ears if ears else "#888888")

    def _update_labels(self):

        pi = self.pi
        s = pi.status

        if pi.online:
            self.conn_label.configure(text="Robot online", bg="#2e7d32")
        else:
            self.conn_label.configure(text="Robot offline", bg="#888888")
        self.info_label.configure(text=pi.host)

        pos = pi.camera_pos if pi.camera_pos is not None else s.get("cameraPos")
        if pos is not None:
            lo, hi = s.get("cameraMin", 10), s.get("cameraMax", 150)
            self.tilt_label.configure(text=f"tilt {pos} ({lo}…{hi})")

        lines = []
        if s.get("batPercent") is not None and s.get("batVolt") is not None:
            try:
                lines.append(f"Battery: {s['batPercent']} % ({float(s['batVolt']):.2f} V)")
            except (TypeError, ValueError):
                pass
        if "irLeft" in s:
            lines.append(f"IR sensors: {s.get('irLeft')} / {s.get('irMiddle')} / {s.get('irRight')}")
        self.sensor_label.configure(text="\n".join(lines))

        via = self._via()
        self.drive_hint.configure(
            text="Hold a button to drive; the robot stops when you let go. "
                 + ("Driving through the PathFollower (it stops in front of obstacles)." if via == "link" else
                    "Driving through the Pi (only the Teensy's IR sensors stop the robot)."))
