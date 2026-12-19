"""
Robot tab of the window: the PathFollower robot on the floor plan.

    map      floor plan with the locations and paths of the navigation
             editor, the robot (position, heading), its route and trail
             click a location: drive there / tell the robot it stands there
    Drive    go to a location, drive by hand, upload the map
    Settings the robot's settings (speeds, distances, switches)
    Service  calibration, guide surfaces, sensor recording, taught route, restart
    below    what the robot reports, and a line for console commands

The tab only talks to robot_link.RobotLink and reads the map through
robot_map.RobotMap. Without a robot it can be tried with robot_sim.py:

    python -m robofriend.robot_tab            only this tab, no assistant
    python robot_sim.py --nav ../PathFollower/floorplan/nav

Pillow is needed for the floor plan picture (pip install pillow); without
it the map is drawn on a plain background.
"""

import math
import os
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import font as tkfont
from tkinter import filedialog, messagebox, ttk

from . import robot_recording
from .robot_map import RobotMap, is_junction

try:
    from PIL import Image, ImageDraw
except ImportError:                      # the map works without the picture
    Image = ImageDraw = None

COLORS = {
    "bg": "#dddddd", "path": "#1565c0", "node": "#6a1b9a", "home": "#ef6c00", "route": "#ff6f00",
    "trail": "#2e7d32", "robot": "#d81b60", "robot_old": "#888888", "scan": "#00838f", "guide": "#00897b", "door": "#6d4c41",
    "taught": "#8d6e63", "target": "#ffd600", "rec_track": "#37474f",
}
REC_COLORS = ((245, 124, 0), (198, 40, 40))      # sensor recording: low object, wall height

STATE_TEXT = {
    "IDLE": ("Ready", "#2e7d32"), "FOLLOW": ("Driving", "#1565c0"), "ALIGN": ("Turning", "#1565c0"),
    "OVERRIDE": ("Paused", "#ef6c00"), "MANUAL": ("Manual", "#6a1b9a"), "TEACH": ("Teaching", "#6a1b9a"),
    "SCAN": ("Scanning", "#00838f"), "CAL": ("Calibrating", "#00838f"),
}

# key -> (label, unit, step); the order is the order in the form. Unknown keys of a newer firmware are added below.
SETTING_LABELS = {
    "vCruise": ("Driving speed", "mm/s", 10), "vTeleop": ("Manual speed", "mm/s", 10),
    "wTeleop": ("Manual turning speed", "rad/s", 0.1), "lookahead": ("Look-ahead distance", "mm", 10),
    "resumeMs": ("Continue after manual driving", "ms (0 = never)", 500),
    "obstStop": ("Stop in front of obstacles", "mm", 10), "halfWidth": ("Half robot width", "mm", 5),
    "cliffOn": ("Stop at stairs and edges", "", 0), "cliffStop": ("Stop before an edge", "mm", 10),
    "guideOn": ("Correct the position at the guide walls while driving", "", 0),
    "sideGuideOn": ("... also with the side sensors (needs the above)", "", 0),
    "snap": ("On arrival assume the exact location (maps without guide walls)", "", 0),
    "tofOffsetX": ("ToF distance sensor in front of the axle", "mm", 5),
    "col0Left": ("ToF distance sensor: left/right as checked on the Robofriend (off = mirrored)", "", 0),
    "motorInvL": ("Left motor reversed", "", 0), "motorInvR": ("Right motor reversed", "", 0),
}

DRIVE_KEYS = {"Up": "8", "Down": "2", "Left": "4", "Right": "6",
              "KP_Up": "8", "KP_Down": "2", "KP_Left": "4", "KP_Right": "6", "KP_Home": "7", "KP_Prior": "9",
              "KP_8": "8", "KP_2": "2", "KP_4": "4", "KP_6": "6", "KP_7": "7", "KP_9": "9"}

ERROR_TEXT = {
    "busy": "the robot is busy", "run_cal_first": "the robot is not calibrated yet (Service: Calibrate)",
    "tof_required": "the ToF distance sensor does not work", "unknown_location": "the robot does not know this location",
    "position_unconfirmed": "after its reset the robot must know whether its position on the map is right "
                            "(Drive: Position on the map is right, or Set...)",
    "position_unknown": "the robot lost its position in a reset: tell it where it stands (Drive: Set...)",
    "floor_not_fitted": "the robot has no floor plane yet and does not drive by itself; it tries again while it "
                        "stands still (put it on free floor, or Service: Fit the floor)",
    "settings_save_failed": "the robot could not store its settings (they are lost at the next start)",
    "floor_save_failed": "the robot could not store its floor fit",
    "unknown_mark": "the robot does not know this location",
    "not_near_a_path": "the robot is not near a path: drive it onto one, or tell it where it stands",
    "no_route": "there is no path to this location", "route_too_long": "the way is too long for the robot",
    "no_map_and_no_trained_path": "the robot has no map yet (Drive: Upload map)",
    "not_at_a_location": "the robot does not stand on a location",
    "nav_file_invalid": "the map stored on the robot is damaged: upload it again",
    "hub_refused_token": "the assistant refused the robot's token",
    "out_of_memory": "the robot is out of memory (restart it)",
    "nav_out_of_memory": "the robot has too little memory to load its map (restart it)",
}

LOW_MEMORY_BLOCK = 44 * 1024     # a map upload needs up to 32 KB in one piece, and 10 KB more to check it



def guide_certainty_text(g):
    """The part of the "guide" answer from firmware 0.9.1: skipped corrections, side sensors, pose uncertainty."""
    sk, sd = g.get("skipped"), g.get("side")
    if not isinstance(sk, dict):
        return ""
    t = (f"; not corrected: {sk.get('small_mm', 0)} + {sk.get('small_deg', 0)} too small to be sure (position, heading), "
         f"{sk.get('implausible_mm', 0)} + {sk.get('implausible_deg', 0)} implausible; "
         f"pose uncertain by {g.get('sigma_mm', 0):.0f} mm, {g.get('sigma_deg', 0):.2f} deg")
    if isinstance(sd, dict) and sd.get("frames"):
        t += (f"; side sensors: {sd.get('fixes', 0)} corrections ({sd.get('heading', 0)} of the heading) from "
              f"{sd.get('lines', 0)} wall lines, {sd.get('disagree', 0)} times their angle disagreed with the "
              f"distance trend (check yawcal)")
    if isinstance(sd, dict) and sd.get("on") == 0:
        t += "; side corrections switched off (Settings)"
    return t

def memory_text(mem):
    """Status "mem" {free, blk, min} (bytes) -> line for the device information, or None if not reported."""

    if not mem or "free" not in mem:
        return None

    text = f"Memory: {mem['free'] // 1024} KB free, largest block {mem.get('blk', 0) // 1024} KB, " \
           f"lowest since start {mem.get('min', 0) // 1024} KB"
    if mem.get("blk", 0) < LOW_MEMORY_BLOCK:
        text += "  -  LOW: a map upload may fail, restart the robot"

    return text


RESET_REASONS = {
    "power_on": "power switched on, or reset through the USB port / reset button", "external": "reset line",
    "software": "update or restart command", "crash": "the firmware CRASHED",
    "interrupt_watchdog": "the firmware was STUCK (interrupt watchdog)",
    "task_watchdog": "the firmware was STUCK (task watchdog)", "watchdog": "the firmware was STUCK (watchdog)",
    "brownout": "the supply VOLTAGE was too low",
}


FLOOR_WHY = {
    "leans_sideways": "leans sideways", "height_out_of_range": "height impossible",
    "pitch_out_of_range": "tilt impossible", "too_few_floor_zones": "too few floor zones",
    "too_few_lines": "floor seen on too few lines", "not_flat": "not flat",
}


def obstacle_text(data):
    """Where the obstacle was (details of the firmware from v0.8.5), '' without them."""

    if "z_mm" not in data:
        return ""
    y = data.get("y_mm", 0)
    side = "straight ahead" if abs(y) < 50 else f"{abs(y) / 10:.0f} cm {'left' if y > 0 else 'right'}"
    text = (f": {data.get('tof_mm', 0) / 10:.0f} cm ahead, {data.get('z_mm', 0) / 10:.0f} cm above the floor, {side}, "
            f"{data.get('zones')} zones (stops at {data.get('thr_mm', 0) / 10:.0f} cm)")
    if not data.get("fl"):
        text += " - NO FLOOR FIT: maybe the floor itself"
    return text


def describe_event(data):
    """One line of the robot's console (a dict) -> (text for the log, tag) or None to hide it."""

    if "error" in data:
        err = str(data["error"])
        return "Error: " + ERROR_TEXT.get(err, err.replace("_", " ")), "error"

    event = data.get("event")
    mark = data.get("mark", "")

    if event == "reset":
        reason = data.get("reason")
        bad = data.get("crashed") or reason == "brownout"
        return f"Robot started: {RESET_REASONS.get(reason, reason)}", "error" if bad else "event"
    if event == "before_reset":
        return (f"Before that: {data.get('state')}, running {data.get('up_s', 0):.0f} s, memory "
                f"{data.get('free', 0) // 1024} KB free, lowest {data.get('min', 0) // 1024} KB, "
                f"{data.get('alloc_fails', 0)} failed requests, free stacks {data.get('stk')}"), "event"
    if event == "crash":
        return (f"{'Crash' if data.get('fresh') else 'Older crash stored on the robot'}: task {data.get('task')}, "
                f"cause {data.get('cause')}. Decode it with PathFollower/decode_crash.py"), \
               "error" if data.get("fresh") else "event"
    if event == "pose_restored":
        if not data.get("known"):
            return "The reset wiped the robot's position: tell it where it stands", "error"
        return ("Position from before the reset restored. Check it on the map, then confirm it or set the right one"
                + (" (it was driving: it may stand a little further on)" if data.get("moving") else "")), "warn"
    if event == "pose_confirmed":
        return "Position confirmed", "good"
    floor = data.get("floor")
    if floor == "fit_rejected":
        why = FLOOR_WHY.get(data.get("why"), str(data.get("why", "")).replace("_", " "))
        return (f"Floor fit not used ({why}): {data.get('height_mm')} mm, {data.get('pitch_deg')} deg, "
                f"{data.get('inliers')} floor zones on {data.get('lines')} lines, {data.get('rms_mm')} mm rough; "
                f"last good fit {data.get('ref_pitch_deg')} deg"), "warn"
    if floor in ("mounting", "reference"):
        return f"Floor: the plane of the last good fit is used ({data.get('pitch_deg')} deg), the floor in view fits it", "event"
    if floor == "fitted":
        return (f"Floor fitted: sensor {data.get('height_mm')} mm high, tilted {data.get('pitch_deg')} deg"
                + (" (only a few floor zones, close to the last good fit)" if data.get("quality") == "near_reference"
                   else "") + (", stored as the new reference" if data.get("ref_saved") else "")), "good"
    if floor == "failed":
        return ("Floor fit failed: " + (str(data.get("reason")).replace("_", " ") if data.get("reason")
                                        else f"{data.get('valid_zones')} zones with an echo, no usable floor plane")), "warn"
    if floor == "retry":
        return (f"No floor plane yet (try {data.get('tries')}): the robot does not drive by itself. It tries again in "
                f"{data.get('next_s')} s while it stands still. Put it on free floor, nothing close in front."), "error"
    if floor == "retry_ok":
        return f"Floor plane found after {data.get('tries')} tries: the robot can drive again", "good"
    if data.get("warning") == "floor_not_fitted":
        return "No floor plane at the start: the robot tries again while it stands still and does not drive by itself", "error"
    if event == "settings_restored":
        values = ", ".join(f"{SETTING_LABELS.get(k, (k,))[0]} {data['robot'].get(k)} -> {v:g}"
                           if not isinstance(v, bool) else f"{SETTING_LABELS.get(k, (k,))[0]} {'on' if v else 'off'}"
                           for k, v in data.get("values", {}).items())
        return f"The robot had lost settings set here; sent again: {values}", "warn"
    if event == "settings_saved":
        return None                                  # the Settings page shows the values
    if event == "goto":
        if data.get("map"):
            return f"Driving to {mark} ({data.get('len_mm', 0) / 1000:.1f} m)", "event"
        return f"Driving to {mark} (taught route)", "event"
    if event == "arrived":
        text = f"Arrived at {mark}"
        if data.get("guide_fixes"):
            text += f" (last correction at the walls {data.get('blind_mm', 0) / 1000:.1f} m ago)"
        return text, "good"
    if event == "aborted":
        if data.get("reason") == "hub":
            return "Stopped", "warn"
        why = { "user": "stopped at the console", "off_path": "too far from the path",
               "stalled": "the wheels are blocked",
               "cannot_rejoin_too_far": "too far from the path to continue"}.get(data.get("reason"),
                                                                              str(data.get("reason")))
        return f"Stopped: {why}", "error"
    if event == "waiting" and data.get("reason") == "door":
        return "Waiting in front of a closed door", "warn"
    if event == "waiting" and data.get("reason") == "tof_stale":
        return f"Waiting: the ToF distance sensor sends no pictures (last one {data.get('age_ms', '?')} ms ago)", "warn"
    if event == "waiting":
        return "Waiting: something is in the way" + obstacle_text(data), "warn"
    if event == "resumed":
        return "The way is free again", "event"
    if event == "cliff":
        return "Stopped at an edge (stairs?)", "error"
    if event == "override":
        return "Paused" + (" - driving by hand" if data.get("reason") == "manual" else ""), "warn"
    if event == "rejoin":
        return "Continuing the route", "event"
    if event == "back_on_path":
        return None
    if event == "guide_found":
        return f"Guide wall found after {data.get('after_mm', 0) / 1000:.1f} m: position corrected by " \
               f"{math.hypot(data.get('dx', 0), data.get('dy', 0)):.0f} mm, {data.get('dth_deg', 0):.1f} deg", "event"
    if event == "guide_step":
        return None                                  # only for the robot log (robot_log.py)
    if event == "relocalized_manually":
        if not mark:
            note = " - too far from the paths to drive by the map; drive it onto a path first" if data.get("note") else ""
            return f"Position set by hand ({data.get('th_deg', 0):.0f} deg){note}", "warn" if note else "event"
        return f"The robot now stands on {mark}", "event"
    if event == "tofrec":
        return ("Sensor recording on" if data.get("on") else "Sensor recording off"), "event"
    if event == "nav_loaded":
        guides = data.get("guides", 0)
        return f"Map loaded: {data.get('nodes')} locations, {data.get('edges')} paths" + \
               (f", {guides} guide walls" if guides else "") + \
               (f", {data['doors']} doors" if data.get("doors") else ""), "good"
    if event in ("manual_blocked", "override_blocked", "teach_blocked"):
        return "Cannot drive forward: " + ("edge ahead" if data.get("reason") == "cliff"
                                           else "obstacle ahead" + obstacle_text(data)), "warn"
    if event == "stalled":
        return "The wheels are blocked", "error"
    if isinstance(data.get("guide"), dict):           # answer to the command "guide"
        g = data["guide"]
        if not g.get("surfaces") and not g.get("doors"):
            return "Guide walls: the map on the robot has none (mark them, export, upload)", "warn"
        return (f"Guide walls: {g.get('surfaces')} on the map, correction {'on' if g.get('on') else 'OFF'}; "
                f"{g.get('fixes', 0)} corrections in {g.get('updates', 0)} checks, {g.get('lines', 0)} straight walls seen, "
                f"{g.get('no_surface', 0)} of them not on the map; last correction {g.get('blind_mm', 0) / 1000:.1f} m ago; "
                f"longest check {g.get('max_us', 0) / 1000:.1f} ms" + guide_certainty_text(g)), "event"
    if "link" in data:
        return None                                  # shown in the status bar
    if "state" in data and "x" in data:
        return None                                  # the periodic console status

    return None, None                                # unknown: shown as it is


class _ScrollPage(ttk.Frame):
    """A page of the side panel that scrolls when the window is too low for it."""

    def __init__(self, parent):

        super().__init__(parent)
        self.canvas = tk.Canvas(self, highlightthickness=0)
        bar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas, padding=6)
        window = self.canvas.create_window(0, 0, window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=bar.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        bar.pack(side="right", fill="y")

        self.inner.bind("<Configure>", lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(window, width=e.width))
        for widget in (self.canvas, self.inner):
            widget.bind("<Enter>", lambda e: self._wheel(True))
            widget.bind("<Leave>", lambda e: self._wheel(False))

    def _wheel(self, on):

        for sequence, amount in (("<MouseWheel>", None), ("<Button-4>", -2), ("<Button-5>", 2)):
            if on:
                self.canvas.bind_all(sequence, lambda e, a=amount: self._scroll(e, a))
            else:
                self.canvas.unbind_all(sequence)

    def _scroll(self, event, amount):

        if self.inner.winfo_height() > self.canvas.winfo_height():
            self.canvas.yview_scroll(amount if amount is not None else (-2 if event.delta > 0 else 2), "units")


class RobotTab:

    def __init__(self, notebook, root, link, folder):
        """
        notebook: ttk.Notebook the tab is added to
        link:     robot_link.RobotLink
        folder:   PathFollower/floorplan (map, navigation files, editor)
        """

        self.root = root
        self.notebook = notebook
        self.link = link
        self.map = RobotMap(folder)
        self.record_dir = os.path.join(folder, "recordings")
        self.shown_rec = None                # robot_recording.Recording laid over the map
        self._rec_drawn = -1                 # number of cells when the map was drawn last

        self.rev = {}                        # last seen counters of the link
        self.event_seq = -1
        self.results = queue.Queue()         # (text, tag) from worker threads
        self.trail = deque(maxlen=4000)      # (x, y) in map metres
        self.setting_vars = {}               # key -> (tk variable, is_bool)
        self.settings_dirty = False
        self.speed_held = False              # the speed slider is being dragged: robot answers do not move it
        self.drive_key = None
        self.drive_job = None
        self.key_stop_job = None
        self.tick_count = 0
        self.visible = False
        self._bg_image = None                # PIL image of the floor plan
        self._bg_extent = None
        self._photo = None
        self._static_job = None
        self._pan = None
        self._press = None
        self._node_items = {}                # canvas item -> location
        self._placing = None                 # placing the robot on the map, see place_start

        self.tab = ttk.Frame(notebook)
        notebook.add(self.tab, text="Robot")
        self.em = tkfont.nametofont("TkDefaultFont").measure("0")     # widths follow the font size
        self.wrap = 34 * self.em

        self._build_top()
        self._build_log()                    # packed at the bottom before the body, so it stays visible

        body = ttk.PanedWindow(self.tab, orient="horizontal")
        body.pack(fill="both", expand=True, padx=4, pady=2)
        left = ttk.Frame(body)
        body.add(left, weight=1)
        self.side = ttk.Notebook(body, width=40 * self.em)
        body.add(self.side, weight=0)

        self._build_map(left)
        self._build_drive_page()
        self._build_settings_page()
        self._build_service_page()

        self._load_background()
        self.root.after(200, self._first_fit)
        self.root.after(100, self._tick)

    # ============================================================
    # Layout
    # ============================================================

    def _build_top(self):

        bar = ttk.Frame(self.tab, padding=(6, 5))
        bar.pack(fill="x")

        self.conn_label = tk.Label(bar, text="No robot", fg="white", bg="#888888",
                                   font=("Segoe UI", 10, "bold"), padx=10, pady=3)
        self.conn_label.pack(side="left")
        self.state_label = tk.Label(bar, text="", fg="white", bg="#888888",
                                    font=("Segoe UI", 10, "bold"), padx=10, pady=3)
        self.state_label.pack(side="left", padx=6)
        self.info_label = ttk.Label(bar, text="", font=("Segoe UI", 10))
        self.info_label.pack(side="left", padx=6)

        self.stop_button = tk.Button(bar, text="STOP", fg="white", bg="#c62828", activebackground="#e53935",
                                     activeforeground="white", font=("Segoe UI", 12, "bold"), width=9,
                                     command=self.stop)
        self.stop_button.pack(side="right")

    def _build_map(self, parent):

        tools = ttk.Frame(parent)
        tools.pack(fill="x", pady=(0, 2))

        self.show = {}
        for key, text, on in (("paths", "Paths", True), ("names", "Names", True), ("trail", "Trail", True),
                              ("guides", "Guide walls, doors", True), ("taught", "Taught route", False),
                              ("sensor", "Sensor recording", True)):
            var = tk.BooleanVar(value=on)
            self.show[key] = var
            ttk.Checkbutton(tools, text=text, variable=var, command=self.redraw).pack(side="left", padx=(0, 6))

        ttk.Button(tools, text="Fit", width=4, command=self.fit).pack(side="right")
        ttk.Button(tools, text="Clear trail", width=10, command=self._clear_trail).pack(side="right", padx=4)

        self.canvas = tk.Canvas(parent, bg=COLORS["bg"], highlightthickness=1, highlightbackground="#aaaaaa",
                                takefocus=1)
        self.canvas.pack(fill="both", expand=True)

        self.map_hint = ttk.Label(parent, text="", foreground="#b26a00", justify="left")

        c = self.canvas
        c.bind("<Configure>", lambda e: self.redraw())
        c.bind("<ButtonPress-1>", self._on_press)
        c.bind("<B1-Motion>", self._on_drag)
        c.bind("<ButtonRelease-1>", self._on_release)
        c.bind("<Double-Button-1>", self._on_double)
        c.bind("<ButtonPress-3>", self._on_right)
        c.bind("<ButtonPress-2>", self._pan_start)
        c.bind("<B2-Motion>", self._pan_move)
        c.bind("<MouseWheel>", lambda e: self.zoom_at(e.x, e.y, 1.2 if e.delta > 0 else 1 / 1.2))
        c.bind("<Button-4>", lambda e: self.zoom_at(e.x, e.y, 1.2))
        c.bind("<Button-5>", lambda e: self.zoom_at(e.x, e.y, 1 / 1.2))
        c.bind("<KeyPress>", self._on_key)
        c.bind("<KeyRelease>", self._on_key_release)
        c.bind("<Motion>", self._place_motion)
        c.bind("<Escape>", lambda e: self._place_cancel() if self._placing else self.stop())

    def _build_drive_page(self):

        outer = _ScrollPage(self.side)
        self.side.add(outer, text="Drive")
        page = outer.inner

        # ---- go to ----
        f = ttk.LabelFrame(page, text="Go to a location", padding=6)
        f.pack(fill="x")
        f.columnconfigure(0, weight=1)
        self.goto_var = tk.StringVar()
        self.goto_box = ttk.Combobox(f, textvariable=self.goto_var, state="readonly")
        self.goto_box.grid(row=0, column=0, sticky="ew")
        ttk.Button(f, text="Go", width=6, command=lambda: self.go(self.goto_var.get())).grid(
            row=0, column=1, padx=(4, 0))
        ttk.Button(f, text="Go home", command=lambda: self.go("home")).grid(
            row=1, column=0, columnspan=2, sticky="ew", pady=(4, 0))
        ttk.Label(f, text="Or click a location on the map.", foreground="#777").grid(
            row=2, column=0, columnspan=2, sticky="w", pady=(2, 0))

        # ---- driving speed (the robot's setting "vCruise") ----
        f = ttk.LabelFrame(page, text="Driving speed", padding=6)
        f.pack(fill="x", pady=(8, 0))
        f.columnconfigure(0, weight=1)
        self.speed_var = tk.DoubleVar(value=100)
        self.speed_scale = ttk.Scale(f, from_=40, to=400, variable=self.speed_var, command=self._speed_moved,
                                     state="disabled")
        self.speed_scale.grid(row=0, column=0, sticky="ew")
        self.speed_label = ttk.Label(f, text="", width=9, anchor="e")
        self.speed_label.grid(row=0, column=1, padx=(4, 0))
        self.speed_scale.bind("<ButtonPress-1>", lambda e: setattr(self, "speed_held", True))
        self.speed_scale.bind("<ButtonRelease-1>", lambda e: self._speed_send())
        self.speed_scale.bind("<KeyRelease>", lambda e: self._speed_send())
        ttk.Label(f, text="Speed on the way to a location. The robot stores it (also under Settings).",
                  foreground="#777", wraplength=self.wrap, justify="left").grid(
            row=1, column=0, columnspan=2, sticky="w", pady=(2, 0))

        # ---- manual driving ----
        f = ttk.LabelFrame(page, text="Drive by hand", padding=6)
        f.pack(fill="x", pady=(8, 0))
        pad = ttk.Frame(f)
        pad.pack()
        for text, key, row, col in (("↖", "7", 0, 0), ("↑", "8", 0, 1), ("↗", "9", 0, 2),
                                    ("↺", "4", 1, 0), ("■", "5", 1, 1), ("↻", "6", 1, 2),
                                    ("↓", "2", 2, 1)):
            b = tk.Button(pad, text=text, width=4, height=1, font=("Segoe UI", 14), bg="#eceff1")
            b.grid(row=row, column=col, padx=2, pady=2)
            if key == "5":
                b.configure(command=self._drive_stop)
            else:
                b.bind("<ButtonPress-1>", lambda e, k=key: self._drive_start(k))
                b.bind("<ButtonRelease-1>", lambda e: self._drive_stop())
        self.resume_button = ttk.Button(f, text="Continue the route", command=lambda: self.link.key("0"),
                                        state="disabled")
        self.resume_button.pack(fill="x", pady=(6, 0))
        ttk.Label(f, text="Hold a button to drive; the robot stops when you let go. The arrow keys work "
                          "after a click on the map.", foreground="#777", wraplength=self.wrap, justify="left").pack(
            anchor="w", pady=(4, 0))

        # ---- where the robot is ----
        f = ttk.LabelFrame(page, text="The robot stands on", padding=6)
        f.pack(fill="x", pady=(8, 0))
        f.columnconfigure(0, weight=1)
        self.at_var = tk.StringVar()
        self.at_box = ttk.Combobox(f, textvariable=self.at_var, state="readonly")
        self.at_box.grid(row=0, column=0, sticky="ew")
        ttk.Button(f, text="Set...", width=6, command=lambda: self.ask_at(self.at_var.get())).grid(
            row=0, column=1, padx=(4, 0))
        self.place_button = ttk.Button(f, text="Place it on the map", command=self.place_start)
        self.place_button.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(4, 0))
        ttk.Label(f, text="Use this after you carried the robot, or when its position on the map is wrong. "
                          "On the map: click where it stands, then click the way it faces (Esc cancels). "
                          "Only while the robot stands still.",
                  foreground="#777", wraplength=self.wrap, justify="left").grid(row=3, column=0, columnspan=2, sticky="w")
        # after a reset on the way: the robot restored its position, but waits until somebody has checked it
        self.confirm_button = ttk.Button(f, text="Position on the map is right", command=self.confirm_position)
        self.confirm_button.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(4, 0))
        self.confirm_button.grid_remove()

        # ---- map on the robot ----
        f = ttk.LabelFrame(page, text="Map on the robot", padding=6)
        f.pack(fill="x", pady=(8, 0))
        self.map_label = ttk.Label(f, text="", wraplength=self.wrap, justify="left")
        self.map_label.pack(anchor="w")
        row = ttk.Frame(f)
        row.pack(fill="x", pady=(4, 0))
        self.upload_button = ttk.Button(row, text="Upload map to robot", command=self.upload)
        self.upload_button.pack(side="left")
        ttk.Button(row, text="Open editor", command=self.open_editor).pack(side="left", padx=4)

    def _build_settings_page(self):

        outer = _ScrollPage(self.side)
        self.side.add(outer, text="Settings")
        page = outer.inner

        self.settings_frame = ttk.Frame(page)
        self.settings_frame.pack(fill="both", expand=True)
        self.settings_hint = ttk.Label(self.settings_frame, text="The settings appear when the robot is connected.",
                                       foreground="#777", wraplength=self.wrap, justify="left")
        self.settings_hint.grid(row=0, column=0, sticky="w")

        row = ttk.Frame(page)
        row.pack(fill="x", pady=(6, 0))
        self.apply_button = ttk.Button(row, text="Apply", command=self.apply_settings, state="disabled")
        self.apply_button.pack(side="left")
        ttk.Button(row, text="Read again", command=self._reread_settings).pack(side="left", padx=4)
        ttk.Label(page, text="The robot stores the settings itself.", foreground="#777").pack(anchor="w", pady=(4, 0))

    def _build_service_page(self):

        outer = _ScrollPage(self.side)
        self.side.add(outer, text="Service")
        page = outer.inner

        self.device_label = ttk.Label(page, text="", justify="left", wraplength=self.wrap)
        self.device_label.pack(anchor="w")

        def group(title, buttons):
            f = ttk.LabelFrame(page, text=title, padding=6)
            f.pack(fill="x", pady=(8, 0))
            for i, (text, command, confirm) in enumerate(buttons):
                ttk.Button(f, text=text, command=lambda c=command, q=confirm: self.command(c, confirm=q)).grid(
                    row=i // 2, column=i % 2, sticky="ew", padx=2, pady=2)
            f.columnconfigure(0, weight=1)
            f.columnconfigure(1, weight=1)
            return f

        group("Calibration", [
            ("Calibrate", "cal", "The robot drives about 1.5 m forward and turns on the spot.\n"
                                 "Put it on free floor first."),
            ("Fit the floor", "floorcal", None),
            ("Side sensors' yaw", "yawcal", "Then drive the robot straight beside a straight wall (0.4 to 2 m away), "
                                            "at least 1.5 m.\nIt ends by itself after 2.5 m."),
            ("Motor test", "test", "The robot drives forward for one second."),
            ("Drive 1 m", "dist", "The robot drives 1 m forward. Measure the real distance, then send "
                                  "\"scale <mm>\" in the command line below."),
        ])
        group("Guide walls (position correction)", [
            ("Counters", "guide", None),
            ("List locations", "list", None),
        ])
        f = ttk.LabelFrame(page, text="Sensor recording (for analysis)", padding=6)
        f.pack(fill="x", pady=(8, 0))
        self.record_button = ttk.Button(f, text="Start recording", command=self.record_toggle)
        self.record_button.grid(row=0, column=0, sticky="ew", padx=2, pady=2)
        ttk.Button(f, text="Show a recording...", command=self.record_open).grid(row=0, column=1, sticky="ew", padx=2, pady=2)
        ttk.Button(f, text="Hide", command=self.record_hide).grid(row=1, column=1, sticky="ew", padx=2, pady=2)
        ttk.Button(f, text="Update plan overlay", command=self.plan_overlay).grid(row=1, column=0, sticky="ew", padx=2, pady=2)
        f.columnconfigure(0, weight=1)
        f.columnconfigure(1, weight=1)
        self.record_label = ttk.Label(f, text="Records what the ToF distance sensor sees while the robot drives, "
                                              "and draws it on the map.", justify="left", wraplength=self.wrap - 2 * self.em)
        self.record_label.grid(row=2, column=0, columnspan=2, sticky="w", padx=2, pady=(4, 0))

        f = group("Taught route (without a map)", [
            ("Teach new", "teach", "The robot must stand on the homebase. A new route replaces the stored one."),
            ("Add a run", "retrain", "The robot must stand on the homebase. Drive the same route again."),
            ("Save", "save", None),
            ("Cancel", "cancel", None),
        ])
        self.mark_var = tk.StringVar()
        entry = ttk.Entry(f, textvariable=self.mark_var)
        entry.grid(row=2, column=0, sticky="ew", padx=2, pady=2)
        entry.bind("<Return>", lambda e: self._mark())
        ttk.Button(f, text="Mark location", command=self._mark).grid(row=2, column=1, sticky="ew", padx=2, pady=2)
        ttk.Button(f, text="Delete the taught route", command=lambda: self.command(
            "clear", confirm="The taught route is deleted. The map is not affected.")).grid(
            row=3, column=0, columnspan=2, sticky="ew", padx=2, pady=2)

        ttk.Button(page, text="Restart the robot", command=self._reboot).pack(anchor="w", pady=(10, 0))

    def _build_log(self):

        row = ttk.Frame(self.tab)
        row.pack(side="bottom", fill="x", padx=4, pady=(0, 4))
        ttk.Label(row, text="Command:").pack(side="left")
        self.command_var = tk.StringVar()
        entry = ttk.Entry(row, textvariable=self.command_var, font=("Consolas", 9))
        entry.pack(side="left", fill="x", expand=True, padx=4)
        entry.bind("<Return>", lambda e: self._send_command_line())
        ttk.Button(row, text="Send", command=self._send_command_line).pack(side="left")

        frame = ttk.Frame(self.tab)
        frame.pack(side="bottom", fill="x", padx=4, pady=2)
        self.log = tk.Text(frame, height=5, wrap="word", state="disabled", font=("Segoe UI", 9), padx=6, pady=3)
        bar = ttk.Scrollbar(frame, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=bar.set)
        self.log.pack(side="left", fill="x", expand=True)
        bar.pack(side="right", fill="y")
        self.log.tag_configure("time", foreground="#999999")
        self.log.tag_configure("error", foreground="#c62828")
        self.log.tag_configure("warn", foreground="#b26a00")
        self.log.tag_configure("good", foreground="#2e7d32")
        self.log.tag_configure("event", foreground="#222222")
        self.log.tag_configure("raw", foreground="#666666", font=("Consolas", 8))
        self.log.tag_configure("own", foreground="#1565c0")

    def log_add(self, text, tag="event"):

        at_end = self.log.yview()[1] > 0.98
        self.log.configure(state="normal")
        self.log.insert("end", time.strftime("%H:%M:%S  "), "time", text + "\n", tag)
        lines = int(self.log.index("end-1c").split(".")[0])
        if lines > 600:
            self.log.delete("1.0", f"{lines - 600}.0")
        self.log.configure(state="disabled")
        if at_end:
            self.log.see("end")

    # ============================================================
    # View: map metres <-> canvas pixels
    # ============================================================

    def _extent(self):
        """(left, bottom, right, top) in metres of what "Fit" shows."""

        if self.map.size:
            return 0.0, 0.0, self.map.size[0], self.map.size[1]

        pts = [self.map.to_map(n["x"], n["y"]) for n in (self.map.nav["nodes"] if self.map.nav else [])]
        pts += list(self.trail)[-200:] or [(0.0, 0.0)]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]

        return min(xs) - 1.5, min(ys) - 1.5, max(xs) + 1.5, max(ys) + 1.5

    def _first_fit(self):
        if self.canvas.winfo_width() < 50:               # the tab was never shown yet
            self.root.after(300, self._first_fit)
            return
        self.fit()

    def fit(self):

        width = max(100, self.canvas.winfo_width())
        height = max(100, self.canvas.winfo_height())
        left, bottom, right, top = self._extent()

        self.scale = min(width / (right - left), height / (top - bottom)) * 0.97
        self.vx = (left + right) / 2 - width / 2 / self.scale
        self.vy = (bottom + top) / 2 + height / 2 / self.scale
        self.redraw()

    def w2s(self, x, y):
        return (x - self.vx) * self.scale, (self.vy - y) * self.scale

    def s2w(self, px, py):
        return self.vx + px / self.scale, self.vy - py / self.scale

    def zoom_at(self, px, py, factor):

        if not hasattr(self, "scale"):
            return
        x, y = self.s2w(px, py)
        self.scale = min(800.0, max(5.0, self.scale * factor))
        self.vx = x - px / self.scale
        self.vy = y + py / self.scale
        self.redraw()

    def _pan_start(self, event):
        if hasattr(self, "scale"):
            self._pan = (event.x, event.y, self.vx, self.vy)

    def _pan_move(self, event):
        if self._pan:
            x0, y0, vx, vy = self._pan
            self.vx = vx - (event.x - x0) / self.scale
            self.vy = vy + (event.y - y0) / self.scale
            self.redraw(fast=True)

    # ============================================================
    # Drawing
    # ============================================================

    def _load_background(self):

        self._bg_image = self._bg_extent = None

        if Image is None or not self.map.picture:
            return
        try:
            self._bg_image = Image.open(self.map.picture[0]).convert("RGB")
            self._bg_extent = self.map.picture[1]
        except OSError as error:
            print("[ROBOT] Cannot read the floor plan picture:", repr(error))

    def redraw(self, fast=False):
        """Draw everything again (after a pause of a few ms, so quick changes are drawn once)."""

        if self._static_job:
            self.root.after_cancel(self._static_job)
        self._static_job = self.root.after(15 if fast else 2, lambda: self._redraw(fast))

    def _redraw(self, fast=False):

        self._static_job = None
        if not hasattr(self, "scale"):
            return

        c = self.canvas
        c.delete("all")
        self._node_items = {}
        width, height = c.winfo_width(), c.winfo_height()

        if self._bg_image is not None and width > 1 and height > 1:
            im = self._bg_image
            left, bottom, right, top = self._bg_extent
            kx, ky = im.width / (right - left), im.height / (top - bottom)
            x0, y1 = self.vx, self.vy
            x1, y0 = self.s2w(width, height)
            box = ((x0 - left) * kx, (top - y1) * ky, (x1 - left) * kx, (top - y0) * ky)
            coarse = fast or self.scale * (right - left) / im.width > 1.5
            view = im.transform((width, height), Image.Transform.EXTENT, box,
                                Image.Resampling.NEAREST if coarse else Image.Resampling.BILINEAR,
                                fillcolor=(221, 221, 221))
        else:
            view = None

        rec = self.shown_rec if self.show["sensor"].get() else None
        self._rec_drawn = len(rec.cells) if rec else -1
        if rec and Image is not None and width > 1 and height > 1:
            if view is None:
                view = Image.new("RGB", (width, height), (221, 221, 221))
            draw = ImageDraw.Draw(view)
            size = max(2.0, robot_recording.CELL_MM / 1000.0 * self.scale)
            half = robot_recording.CELL_MM / 2.0
            for (ix, iy), kind in list(rec.cells.items()):
                x, y = self.w2s(*self.map.to_map(ix * robot_recording.CELL_MM + half, iy * robot_recording.CELL_MM + half))
                if -size <= x <= width + size and -size <= y <= height + size:
                    draw.rectangle((x - size / 2, y - size / 2, x + size / 2, y + size / 2), fill=REC_COLORS[kind])

        if view is not None:
            self._photo = tk.PhotoImage(width=width, height=height, format="PPM",
                                        data=b"P6 %d %d 255\n" % (width, height) + view.tobytes())
            c.create_image(0, 0, image=self._photo, anchor="nw")

        if rec and len(rec.track) > 1:
            flat = [v for p in rec.track for v in self.w2s(*self.map.to_map(*p))]
            c.create_line(*flat, fill=COLORS["rec_track"], width=1)

        nav = self.map.nav
        if nav:
            if self.show["guides"].get():
                for a, b in nav.get("guides", []):
                    flat = [v for p in (a, b) for v in self.w2s(*self.map.to_map(*p))]
                    c.create_line(*flat, fill=COLORS["guide"], width=4, capstyle="butt")
                for d in nav.get("doors", []):
                    flat = [v for p in (d["a"], d["b"]) for v in self.w2s(*self.map.to_map(*p))]
                    c.create_line(*flat, fill=COLORS["door"], width=5, capstyle="butt")
            if self.show["paths"].get():
                for e in nav["edges"]:
                    flat = [v for p in e["pts"] for v in self.w2s(*self.map.to_map(*p))]
                    c.create_line(*flat, fill=COLORS["path"], width=2, capstyle="round", joinstyle="round")
            for i, n in enumerate(nav["nodes"]):
                x, y = self.w2s(*self.map.to_map(n["x"], n["y"]))
                is_way = is_junction(n["name"])                      # drawn small, without the name
                r = 4 if is_way else 7
                color = COLORS["home"] if i == 0 else COLORS["node"]
                item = c.create_oval(x - r, y - r, x + r, y + r, fill=color, outline="white", width=2)
                self._node_items[item] = n
                if n["th"] is not None:
                    t = math.radians(self.map.heading_to_map(n["th"]))
                    c.create_line(x, y, x + 16 * math.cos(t), y - 16 * math.sin(t), fill=color, width=2, arrow="last")
                if self.show["names"].get() and not is_way:
                    c.create_text(x + 10, y - 10, text=n["name"], anchor="w", fill="#222222",
                                  font=("Segoe UI", 9, "bold"))
        elif self.map.error:
            c.create_text(width / 2, 24, text=self.map.error, fill="#555555", width=width - 40)

        self._draw_dynamic()

    def _draw_dynamic(self):
        """The robot and what belongs to it: redrawn with every status."""

        if not hasattr(self, "scale"):
            return

        c = self.canvas
        c.delete("dyn")
        link = self.link
        to_screen = lambda p: self.w2s(*self.map.to_map(*p))  # noqa: E731

        if self.show["taught"].get() and link.path.get("src") != "nav" and len(link.path["pts"]) > 1:
            flat = [v for p in link.path["pts"] for v in to_screen(p)]
            c.create_line(*flat, fill=COLORS["taught"], width=2, dash=(4, 3), tags="dyn")
            for m in link.path["marks"]:
                x, y = to_screen((m.get("x", 0), m.get("y", 0)))
                c.create_rectangle(x - 4, y - 4, x + 4, y + 4, fill=COLORS["taught"], outline="white", tags="dyn")
                c.create_text(x + 8, y + 8, text=m.get("n", ""), anchor="w", fill=COLORS["taught"],
                              font=("Segoe UI", 8), tags="dyn")

        if self.show["guides"].get():                         # wall points the robot matched to guide walls
            for p in link.scan["pts"]:
                x, y = to_screen(p)
                c.create_rectangle(x - 1, y - 1, x + 1, y + 1, outline=COLORS["scan"], tags="dyn")

        if self.show["trail"].get() and len(self.trail) > 1:
            flat = [v for p in self.trail for v in self.w2s(*p)]
            c.create_line(*flat, fill=COLORS["trail"], width=2, tags="dyn")

        route = link.route()
        if len(route) > 1:
            flat = [v for p in route for v in to_screen(p)]
            c.create_line(*flat, fill="white", width=8, capstyle="round", joinstyle="round", tags="dyn")
            c.create_line(*flat, fill=COLORS["route"], width=5, capstyle="round", joinstyle="round", tags="dyn")

        target = link.target
        node = self.map.node(target) if target else None
        if node:
            x, y = to_screen((node["x"], node["y"]))
            c.create_oval(x - 13, y - 13, x + 13, y + 13, outline=COLORS["target"], width=4, tags="dyn")

        pose = link.pose()
        if pose is not None:
            x, y = to_screen(pose[:2])
            t = math.radians(self.map.heading_to_map(pose[2]))
            r = max(8.0, 0.15 * self.scale)
            color = COLORS["robot"] if link.responding else COLORS["robot_old"]
            c.create_oval(x - r, y - r, x + r, y + r, fill=color, outline="white", width=2, tags="dyn")
            c.create_line(x, y, x + 1.9 * r * math.cos(t), y - 1.9 * r * math.sin(t), fill=color, width=4,
                          arrow="last", arrowshape=(11, 13, 5), tags="dyn")

        self._place_draw()

    # ============================================================
    # Sensor recording
    # ============================================================

    def record_toggle(self):

        link = self.link

        if link.recording_on:
            rec = link.record_stop()
            self.log_add(f"Recording stopped: {rec.summary()}. File: {rec.file}", "own")
            self.redraw()
            return

        if not self._need_robot():
            return
        if not self.link.status.get("tof"):
            self.log_add("The ToF distance sensor of the robot does not work: nothing to record.", "error")
            return

        ok, err = link.record_start(self.record_dir)
        if ok:
            self.shown_rec = link.recording
            self.show["sensor"].set(True)
            self.log_add(f"Recording the ToF distance sensor into {link.recording.file}. Drive the robot now.", "own")
        else:
            self.log_add(f"Recording not started: {err}", "error")
        self.redraw()

    def record_open(self):

        name = filedialog.askopenfilename(parent=self.root, title="Sensor recording", initialdir=self.record_dir
                                          if os.path.isdir(self.record_dir) else None,
                                          filetypes=[("Sensor recordings", "*.jsonl"), ("All files", "*")])
        if not name:
            return

        try:
            self.shown_rec = robot_recording.load(name)
        except (OSError, ValueError) as error:
            self.log_add(f"Cannot read {name}: {error}", "error")
            return

        self.show["sensor"].set(True)
        self.log_add(f"{os.path.basename(name)}: {self.shown_rec.summary()}", "event")
        self.redraw()

    def record_hide(self):
        self.shown_rec = None
        self.redraw()

    def plan_overlay(self):
        """All recordings -> the overlay for correcting the floor plan (floorplan/scan_overlay.py)."""

        script = os.path.join(self.map.folder, "scan_overlay.py")
        if not os.path.exists(script):
            self.log_add(f"Not found: {script}", "error")
            return

        def work():
            done = subprocess.run([sys.executable, script], cwd=self.map.folder, capture_output=True, text=True,
                                  timeout=300)
            lines = [line for line in (done.stdout + done.stderr).splitlines() if line.strip()]
            if done.returncode != 0:
                return "Plan overlay failed: " + (lines[-1] if lines else "no output"), "error"
            unknown = sum(1 for line in lines if line.startswith("  x ")) if lines else 0
            head = next((line for line in lines if "recording(s)" in line), "")
            return (f"Plan overlay updated: {head} {unknown} place(s) where plan and sensor disagree. "
                    "Open floorplan.svg in Inkscape (layer ROBOT SCAN), or look at map/scan_preview.png; "
                    "the list is in map/scan_report.json."), "event"

        self.log_add("Updating the plan overlay from all recordings ...", "own")
        self._background(work)

    def _record_refresh(self):
        """Label and button of the recording; the map gets the new points about once a second."""

        link = self.link
        on = link.recording_on
        self.record_button.configure(text="Stop recording" if on else "Start recording")

        rec = self.shown_rec
        if on:
            text = f"Recording: {link.recording.summary()}"
        elif rec is not None:
            text = f"Shown: {os.path.basename(rec.file or '')}, {rec.summary()}.\n" \
                   "Red = wall height, orange = low objects, grey line = the robot's way."
        else:
            text = "Records what the ToF distance sensor sees while the robot drives, and draws it on the map."
        self.record_label.configure(text=text)

        if rec is not None and self.visible and self.show["sensor"].get() and len(rec.cells) != self._rec_drawn:
            self.redraw()

    def _clear_trail(self):
        self.trail.clear()
        self._draw_dynamic()

    # ============================================================
    # Mouse and keys on the map
    # ============================================================

    def _node_at(self, x, y):

        best = None
        for item, node in self._node_items.items():
            x0, y0, x1, y1 = self.canvas.coords(item)
            d = math.hypot((x0 + x1) / 2 - x, (y0 + y1) / 2 - y)
            if d < 14 and (best is None or d < best[0]):
                best = (d, node)

        return best[1] if best else None

    def _on_press(self, event):
        self.canvas.focus_set()
        if self._placing is not None:
            self._place_click(event)
            return
        self._press = (event.x, event.y)
        self._pan_start(event)

    def _on_drag(self, event):
        if self._placing is not None:
            self._place_motion(event)
            return
        if self._press and math.hypot(event.x - self._press[0], event.y - self._press[1]) > 4:
            self._press = None                               # a drag moves the map
        if self._press is None:
            self._pan_move(event)

    def _on_release(self, event):
        if self._placing is not None:
            return
        self._pan = None
        if self._press is None:
            self.redraw()                                    # sharp picture after moving the map
            return
        self._press = None
        node = self._node_at(event.x, event.y)
        if node:
            self._node_menu(event, node)

    def _on_double(self, event):
        node = self._node_at(event.x, event.y)
        if node:
            self.go(node["name"])

    def _on_right(self, event):
        if self._placing is not None:
            self._place_cancel()
            return
        node = self._node_at(event.x, event.y)
        if node:
            self._node_menu(event, node)
            return
        menu = tk.Menu(self.canvas, tearoff=0)
        menu.add_command(label="The robot stands here...", command=lambda: self.place_start((event.x, event.y)))
        try:
            menu.tk_popup(event.x_root, event.y_root)
        finally:
            menu.grab_release()

    def _node_menu(self, event, node):

        menu = tk.Menu(self.canvas, tearoff=0)
        menu.add_command(label=f"Go to {node['name']}", command=lambda: self.go(node["name"]))
        menu.add_command(label="The robot stands here...", command=lambda: self.ask_at(node["name"]))
        menu.add_command(label="The robot stands here, facing (click on the map)...", command=lambda: self.place_start(
            self.w2s(*self.map.to_map(node["x"], node["y"]))))
        try:
            menu.tk_popup(event.x_root, event.y_root)
        finally:
            menu.grab_release()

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
    # Actions
    # ============================================================

    def _background(self, work):
        """Run work() in a thread; it returns (text, tag) for the log or None."""

        def run():
            try:
                result = work()
            except Exception as error:  # noqa: BLE001
                result = (f"Failed: {error!r}", "error")
            if result:
                self.results.put(result)

        threading.Thread(target=run, name="robot-action", daemon=True).start()

    def _need_robot(self):

        if self.link.responding:
            return True
        self.log_add("No robot connected." if not self.link.connected else "The robot does not answer.", "error")

        return False

    def stop(self):
        """Emergency stop."""

        self._drive_cancel()
        if self.link.stop():
            self.log_add("STOP", "own")
        else:
            self.log_add("No robot connected.", "error")

    def go(self, name):
        """Drive to a location. A drive in progress is stopped first."""

        if not name or not self._need_robot():
            return
        self._drive_cancel()
        self.log_add(f"Go to {name}", "own")
        link = self.link

        def work():
            if link.state not in ("IDLE", "MANUAL"):
                link.stop()
            deadline = time.monotonic() + 2.5
            while link.state != "IDLE" and time.monotonic() < deadline:
                time.sleep(0.05)
            if link.state != "IDLE":
                return "The robot is busy; it did not stop.", "error"
            ok, err = link.goto(name)
            return None if ok else (f"The robot did not take the command ({err}).", "error")

        self._background(work)

    def command(self, text, confirm=None):
        """Send a console command; what the robot does with it appears in the log."""

        if not self._need_robot():
            return
        if confirm and not messagebox.askokcancel("Robot", confirm, parent=self.root):
            return
        self.log_add("> " + text, "own")
        link = self.link

        def work():
            ok, err = link.command(text, wait=2.0)
            return None if ok else (f"The robot did not take the command ({err}).", "error")

        self._background(work)

    def _send_command_line(self):
        text = self.command_var.get().strip()
        if text:
            self.command_var.set("")
            self.command(text)

    def _mark(self):
        name = self.mark_var.get().strip()
        self.mark_var.set("")
        self.command(f"mark {name}" if name else "mark")

    def _reboot(self):
        if self._need_robot() and messagebox.askokcancel("Robot", "Restart the robot?", parent=self.root):
            self.link.reboot()
            self.log_add("Restarting the robot", "own")

    # ---- manual driving: the key is repeated while held (the robot stops 0.7 s after the last one) ----

    def _drive_start(self, key):

        if not self._need_robot():
            return
        self._drive_cancel()
        self.drive_key = key
        self._drive_repeat()

    def _drive_repeat(self):
        if self.drive_key is None:
            return
        self.link.key(self.drive_key)
        self.drive_job = self.root.after(200, self._drive_repeat)

    def _drive_cancel(self):
        if self.drive_job:
            self.root.after_cancel(self.drive_job)
        self.drive_job = None
        self.drive_key = None

    def _drive_stop(self):
        self._drive_cancel()
        self.link.key("5")

    # ---- where the robot is ----

    def confirm_position(self):
        """The position the robot restored after a reset is right: it may drive again."""

        if not self._need_robot():
            return
        link = self.link

        def work():
            ok, err = link.command("confirm", wait=2.0)
            return None if ok else (f"The robot did not take the command ({err}).", "error")

        self._background(work)

    # ---- placing the robot anywhere on the map: click the spot, then the way it faces ----

    def place_start(self, at_px=None):
        """at_px: the spot already chosen (canvas pixels); otherwise the next click chooses it."""

        if not self._need_robot() or not hasattr(self, "scale"):
            return
        if self.link.state != "IDLE":
            self.log_add("Stop the robot first: it can only be placed while it stands still.", "error")
            return
        self._placing = {"at": None, "aim": None, "node": None}
        self.canvas.configure(cursor="crosshair")
        self.canvas.focus_set()
        if at_px is not None:
            self._place_spot(*at_px)
        else:
            self.log_add("Click on the map where the robot stands (Esc or right click: cancel).", "own")

    def _place_spot(self, px, py):
        node = self._node_at(px, py)                     # on a location: exactly there
        spot = self.map.to_map(node["x"], node["y"]) if node is not None else self.s2w(px, py)
        self._placing.update(at=spot, node=node, aim=None)
        self.log_add("Now click the way it faces" + (f" (on {node['name']})" if node else "") + ".", "own")
        self._place_draw()

    def _place_click(self, event):
        if self._placing["at"] is None:
            self._place_spot(event.x, event.y)
            return
        x0, y0 = self._placing["at"]
        x1, y1 = self.s2w(event.x, event.y)
        if math.hypot(x1 - x0, y1 - y0) * self.scale < 15:      # too close to tell a direction
            return
        self._place_send(math.degrees(math.atan2(y1 - y0, x1 - x0)))

    def _place_motion(self, event):
        if self._placing is not None and self._placing["at"] is not None:
            self._placing["aim"] = self.s2w(event.x, event.y)
            self._place_draw()

    def _place_end(self):
        self._placing = None
        self.canvas.configure(cursor="")
        self.canvas.delete("place")

    def _place_cancel(self):
        if self._placing is not None:
            self._place_end()
            self.log_add("Placing cancelled.", "own")

    def _place_draw(self):

        c = self.canvas
        c.delete("place")
        p = self._placing
        if p is None or p["at"] is None or not hasattr(self, "scale"):
            return
        x, y = self.w2s(*p["at"])
        r = max(8.0, 0.15 * self.scale)
        c.create_oval(x - r, y - r, x + r, y + r, outline=COLORS["robot"], width=3, dash=(4, 3), tags="place")
        if p["aim"] is not None:
            ax, ay = self.w2s(*p["aim"])
            if math.hypot(ax - x, ay - y) >= 15:
                c.create_line(x, y, ax, ay, fill=COLORS["robot"], width=3, dash=(6, 4), arrow="last",
                              arrowshape=(11, 13, 5), tags="place")

    def _place_send(self, heading_map):

        p = self._placing
        self._place_end()
        if not self._need_robot():
            return
        if self.link.state != "IDLE":
            self.log_add("Stop the robot first: it can only be placed while it stands still.", "error")
            return
        heading = self.map.heading_to_home(heading_map)
        node = p["node"]
        link = self.link
        if node is not None:
            self.log_add(f"The robot stands on {node['name']}, facing {heading_map % 360:.0f} deg on the map", "own")

            def work():
                ok, err = link.at(node["name"], heading)
                return None if ok else (f"The robot did not take the command ({err}).", "error")
        else:
            x, y = self.map.to_home(*p["at"])
            self.log_add(f"The robot stands at {p['at'][0]:.2f}, {p['at'][1]:.2f} m, facing "
                         f"{heading_map % 360:.0f} deg on the map", "own")

            def work():
                ok, err = link.place(x, y, heading)
                return None if ok else (f"The robot did not take the command ({err}).", "error")

        self._background(work)

    def ask_at(self, name):
        """Dialog: the robot stands on this location - which way does it face?"""

        node = self.map.node(name)
        if node is None or not self._need_robot():
            return
        if self.link.state != "IDLE":
            self.log_add("Stop the robot first.", "error")
            return

        win = tk.Toplevel(self.root)
        win.title("Robot position")
        win.transient(self.root)
        win.resizable(False, False)
        box = ttk.Frame(win, padding=12)
        box.pack()

        ttk.Label(box, text=f"The robot stands on \"{node['name']}\".", font=("Segoe UI", 10, "bold")).pack(anchor="w")
        ttk.Label(box, text="Which way does it face? (directions as on the map)").pack(anchor="w", pady=(4, 6))

        def done(heading_map):
            win.destroy()
            heading = None if heading_map is None else self.map.heading_to_home(heading_map)
            self.log_add(f"The robot stands on {node['name']}"
                         + ("" if heading is None else f", facing {heading_map:.0f} deg on the map"), "own")
            link = self.link

            def work():
                ok, err = link.at(node["name"], heading)
                return None if ok else (f"The robot did not take the command ({err}).", "error")

            self._background(work)

        grid = ttk.Frame(box)
        grid.pack()
        for text, deg, row, col in (("↖", 135, 0, 0), ("↑", 90, 0, 1), ("↗", 45, 0, 2),
                                    ("←", 180, 1, 0), ("→", 0, 1, 2),
                                    ("↙", 225, 2, 0), ("↓", 270, 2, 1), ("↘", 315, 2, 2)):
            tk.Button(grid, text=text, width=4, font=("Segoe UI", 14), command=lambda d=deg: done(d)).grid(
                row=row, column=col, padx=2, pady=2)

        keep = "As drawn in the editor" if node["th"] is not None else "As the robot thinks now"
        ttk.Button(box, text=keep, command=lambda: done(None)).pack(fill="x", pady=(8, 0))
        ttk.Button(box, text="Cancel", command=win.destroy).pack(fill="x", pady=(4, 0))

        win.bind("<Escape>", lambda e: win.destroy())
        win.update_idletasks()
        x = self.root.winfo_rootx() + (self.root.winfo_width() - win.winfo_width()) // 2
        y = self.root.winfo_rooty() + (self.root.winfo_height() - win.winfo_height()) // 2
        win.geometry(f"+{max(0, x)}+{max(0, y)}")
        win.grab_set()

    # ---- map upload ----

    def upload(self):

        if not self._need_robot():
            return
        problems = self.map.check_limits(self.link.limits)
        if problems:
            messagebox.showerror("Upload map", "The robot cannot take this map:\n\n- " + "\n- ".join(problems),
                                 parent=self.root)
            return
        if self.link.state != "IDLE":
            messagebox.showinfo("Upload map", "Stop the robot first: it only takes a new map while it stands still.",
                                parent=self.root)
            return

        files = self.map.files()
        self.upload_button.configure(state="disabled")
        self.log_add("Uploading the map (" + ", ".join(f"{n} {len(d)} bytes" for n, d in files.items()) + ")", "own")
        link = self.link

        def work():
            ok, message = link.upload(files)
            return ("Map " + message if ok else "Upload failed: " + message), ("good" if ok else "error")

        self._background(work)

    def open_editor(self):

        if not os.path.exists(self.map.editor_file):
            messagebox.showerror("Editor", f"Not found: {self.map.editor_file}", parent=self.root)
            return
        try:
            subprocess.Popen([sys.executable, self.map.editor_file], cwd=self.map.folder)
            self.log_add("Navigation editor started. Export there (Ctrl+E); the map here follows.", "own")
        except OSError as error:
            messagebox.showerror("Editor", f"Cannot start the editor:\n{error}", parent=self.root)

    # ---- settings ----

    def _rebuild_settings(self):
        """Build the form from the values the robot sent."""

        values = self.link.settings
        for child in self.settings_frame.winfo_children():
            child.destroy()
        self.setting_vars = {}

        keys = [k for k in SETTING_LABELS if k in values] + sorted(k for k in values if k not in SETTING_LABELS)

        def dirty(*_):
            self.settings_dirty = True
            self.apply_button.configure(state="normal")

        for row, key in enumerate(keys):
            entry = values[key]
            label, unit, step = SETTING_LABELS.get(key, (key, "", 1))

            if "mn" not in entry:                            # a switch
                var = tk.BooleanVar(value=bool(entry.get("v")))
                ttk.Checkbutton(self.settings_frame, text=label, variable=var, command=dirty).grid(
                    row=row, column=0, columnspan=3, sticky="w", pady=1)
                self.setting_vars[key] = (var, True)
            else:
                var = tk.StringVar(value=f"{entry.get('v', 0):g}")
                ttk.Label(self.settings_frame, text=label, wraplength=17 * self.em, justify="left").grid(
                    row=row, column=0, sticky="w", pady=1)
                spin = ttk.Spinbox(self.settings_frame, from_=entry["mn"], to=entry["mx"], increment=step or 1,
                                   textvariable=var, width=7, command=dirty)
                spin.grid(row=row, column=1, sticky="e", padx=4)
                spin.bind("<KeyRelease>", dirty)
                ttk.Label(self.settings_frame, text=unit, foreground="#777").grid(row=row, column=2, sticky="w")
                self.setting_vars[key] = (var, False)

        self.settings_dirty = False
        self.apply_button.configure(state="disabled")

    def apply_settings(self):

        if not self._need_robot():
            return
        values = {}
        for key, (var, is_bool) in self.setting_vars.items():
            try:
                values[key] = bool(var.get()) if is_bool else float(var.get().replace(",", "."))
            except (ValueError, tk.TclError):
                messagebox.showerror("Settings", f"\"{SETTING_LABELS.get(key, (key,))[0]}\" is not a number.",
                                     parent=self.root)
                return
        self.settings_dirty = False                          # the robot answers with the values it uses
        self.link.set_settings(values)
        self.log_add("Settings sent", "own")

    # ---- driving speed slider ----

    SPEED_STEP = 10

    def _speed_moved(self, _value=None):
        """While dragging: snap to the step and show the value."""

        entry = self.link.settings.get("vCruise", {})
        lo, hi = entry.get("mn", 40), entry.get("mx", 400)
        v = min(hi, max(lo, round(self.speed_var.get() / self.SPEED_STEP) * self.SPEED_STEP))
        if v != self.speed_var.get():
            self.speed_var.set(v)
        self.speed_label.configure(text=f"{v:g} mm/s")

    def _speed_send(self):

        self.speed_held = False
        if self.speed_scale.instate(["disabled"]):
            return
        self._speed_moved()
        v = self.speed_var.get()
        if v == self.link.settings.get("vCruise", {}).get("v"):
            return
        if not self._need_robot():
            self._speed_sync(self.link.connected)
            return
        if "vCruise" in self.setting_vars:                  # keep the Settings form in step
            self.setting_vars["vCruise"][0].set(f"{v:g}")
        self.link.set_settings({"vCruise": v})              # the robot answers with the value it uses
        self.log_add(f"Driving speed {v:g} mm/s sent", "own")

    def _speed_sync(self, connected):
        """Show the robot's value; usable only while the robot is connected and has the setting."""

        entry = self.link.settings.get("vCruise")
        if not connected or not entry or "mn" not in entry:
            self.speed_scale.state(["disabled"])
            self.speed_label.configure(text="" if not entry else f"{entry.get('v', 0):g} mm/s")
            return
        self.speed_scale.state(["!disabled"])
        self.speed_scale.configure(from_=entry["mn"], to=entry["mx"])
        if not self.speed_held:
            self.speed_var.set(entry.get("v", 0))
            self.speed_label.configure(text=f"{entry.get('v', 0):g} mm/s")

    def _reread_settings(self):
        self.settings_dirty = False
        if self._need_robot():
            self.link.request("settings")

    # ============================================================
    # Refresh (10 times per second)
    # ============================================================

    def _tick(self):

        try:
            self._refresh()
        except Exception as error:  # noqa: BLE001
            print("[ROBOT] Robot tab:", repr(error))
        self.root.after(100, self._tick)

    def _refresh(self):

        link = self.link
        snap = link.snapshot()
        rev = snap["rev"]
        old = self.rev
        self.rev = rev
        self.tick_count += 1

        try:
            visible = self.notebook.select() == str(self.tab)
        except tk.TclError:
            visible = True
        became_visible = visible and not self.visible
        self.visible = visible

        while True:                                          # results of commands and uploads
            try:
                text, tag = self.results.get_nowait()
            except queue.Empty:
                break
            self.log_add(text, tag)
            self.upload_button.configure(state="normal")

        if rev["link"] != old.get("link"):
            if snap["connected"]:
                self.log_add(f"Robot \"{snap['name']}\" connected ({snap['address']}, firmware {snap['firmware']})",
                             "good")
            elif old:
                self.log_add("The robot disconnected", "error")
                self._drive_cancel()

        for seq, data, line in link.events_after(self.event_seq):
            self.event_seq = seq
            if data is not None and ("tof_row" in data or "floor_model" in data) and \
                    time.monotonic() < link.tof_quiet_until:
                continue                                 # the sensor frame the hub asked for after a stop: log only
            shown = describe_event(data) if data is not None else (None, None)
            if shown is None:
                continue
            self.log_add(*(shown if shown[0] else (line, "raw")))

        if rev["settings"] != old.get("settings") and not self.settings_dirty:
            self._rebuild_settings()
        if rev["settings"] != old.get("settings") or rev["link"] != old.get("link"):
            self._speed_sync(snap["connected"])

        status_changed = rev["status"] != old.get("status")
        pose = link.pose()
        if status_changed and pose is not None:
            point = self.map.to_map(pose[0], pose[1])
            if not self.trail or math.dist(point, self.trail[-1]) > 0.02:
                if self.trail and math.dist(point, self.trail[-1]) > 1.0:
                    self.trail.clear()                       # the robot was set to another place
                self.trail.append(point)

        if self.tick_count % 20 == 1 and self.map.changed_on_disk():
            self.map.reload()
            self._load_background()
            self.log_add("The exported map changed" if self.map.nav else (self.map.error or "No map"), "event")
            self._fill_names()
            self.redraw()
        if self.tick_count == 1:
            self._fill_names()

        if self.tick_count % 5 == 1 or rev["link"] != old.get("link"):
            self._update_labels(snap)
        if self.tick_count % 10 == 2 or rev["link"] != old.get("link"):
            self._record_refresh()

        if visible and (became_visible or rev["path"] != old.get("path") or rev["scan"] != old.get("scan")
                        or status_changed or rev["link"] != old.get("link")):
            if became_visible and not hasattr(self, "scale"):
                self.fit()
            self._draw_dynamic()

    def _fill_names(self):

        for box, var, names in ((self.goto_box, self.goto_var, self.map.names(junctions=False)),
                                (self.at_box, self.at_var, self.map.names())):
            box.configure(values=names)
            if var.get() not in names:
                var.set(names[0] if names else "")

    def _update_labels(self, snap):

        link = self.link
        status = snap["status"]

        if not snap["connected"]:
            self.conn_label.configure(text="No robot", bg="#888888")
        elif not snap["responding"]:
            self.conn_label.configure(text=f"{snap['name']}: no answer", bg="#c62828")
        else:
            self.conn_label.configure(text=str(snap["name"]), bg="#2e7d32")

        state = status.get("s") if snap["responding"] else None
        text, color = STATE_TEXT.get(state, (state or "", "#888888"))
        if state == "FOLLOW" and status.get("blk"):
            text, color = "Waiting (obstacle)", "#ef6c00"
        self.state_label.configure(text=text, bg=color)
        if not text:
            self.state_label.pack_forget()
        elif not self.state_label.winfo_ismapped():
            self.state_label.pack(side="left", padx=6, after=self.conn_label)

        info = ""
        if state:
            target, here = status.get("tgt"), status.get("at")
            if target:
                left = max(0, len(link.route()) - int(status.get("idx", 0))) * 0.05
                info = f"to {target}" + (f", {left:.1f} m left" if link.route() else "")
            elif here:
                info = f"on {here}"
            else:
                node, dist = self.map.nearest(status.get("x", 0), status.get("y", 0))
                if node and dist < 3000:
                    info = f"{dist / 1000:.1f} m from {node['name']}"
            warnings = []
            if status.get("pu"):
                warnings.append("check the position" if status["pu"] == 1 else "position unknown")
            if not status.get("cal"):
                warnings.append("not calibrated")
            if not status.get("tof"):
                warnings.append("no ToF distance sensor")
            if not status.get("imu"):
                warnings.append("no gyro")
            if status.get("clf"):
                warnings.append("edge ahead")
            if warnings:
                info += "   ⚠ " + ", ".join(warnings)
        self.info_label.configure(text=info)
        self.resume_button.configure(state="normal" if state == "OVERRIDE" else "disabled")
        if state and status.get("pu") == 1:
            self.confirm_button.grid()
        else:
            self.confirm_button.grid_remove()

        # ---- the map on the robot ----
        nav = status.get("nav") or {}
        hint = ""
        if self.map.nav is None:
            text, color = self.map.error or "No map.", "#b26a00"
        elif not snap["responding"]:
            text, color = f"{len(self.map.nav['nodes'])} locations, {len(self.map.nav['edges'])} paths exported. " \
                          "Connect the robot to upload them.", "#555555"
        elif link.map_matches(self.map.nav_txt):
            guides = nav.get("guides", 0)
            text, color = f"The robot has this map ({nav.get('nodes')} locations, {nav.get('edges')} paths" \
                          + (f", {guides} guide walls" if guides else "") \
                          + (f", {nav['doors']} doors" if nav.get("doors") else "") + ").", "#2e7d32"
        elif nav.get("ok"):
            text, color = "The robot has a different map. Upload this one.", "#b26a00"
            hint = "The robot has a different map than the one shown: positions may be wrong until you upload it."
        else:
            text, color = "The robot has no map yet. Upload this one.", "#b26a00"
        if self.map.nav is not None and self.map.project_newer():
            text += "\nThe editor's project is newer than its export: export it in the editor (Ctrl+E)."
        self.map_label.configure(text=text, foreground=color)
        self.map_hint.configure(text=hint, wraplength=max(200, self.canvas.winfo_width() - 10))
        if hint and not self.map_hint.winfo_ismapped():
            self.map_hint.pack(fill="x", anchor="w")
        elif not hint and self.map_hint.winfo_ismapped():
            self.map_hint.pack_forget()

        # ---- device ----
        if snap["connected"]:
            up = int(status.get("up", 0))
            lines = [f"{snap['name']}  -  firmware {snap['firmware']}  -  {snap['address']}",
                     f"WiFi {status.get('rssi', '?')} dBm, running {up // 3600} h {up % 3600 // 60} min",
                     "Sensors: " + ", ".join(
                         name + (" ok" if status.get(key) else " MISSING")
                         for name, key in (("distance", "tof"), ("gyro", "imu"), ("floor fit", "fl"))),
                     f"Taught route: {status.get('nm', 0)} locations" if status.get("nm") else "No taught route"]
            memory = memory_text(status.get("mem"))
            if memory:
                lines.insert(2, memory)
            self.device_label.configure(text="\n".join(lines))
        else:
            self.device_label.configure(
                text="No robot connected.\nIt connects by itself when it is switched on and reaches this computer "
                     "(WiFi and address in common/robofriend_secrets.h).")


# ============================================================
# Only this tab, without the assistant
# ============================================================

def main():

    import argparse

    from . import settings as S
    from .remote_audio import RemoteAudioServer
    from .robot_link import RobotLink

    p = argparse.ArgumentParser(description="Robot window without the voice assistant")
    p.add_argument("--port", type=int, default=S.REMOTE_PORT)
    p.add_argument("--floorplan", default=S.ROBOT_FLOORPLAN_DIR)
    args = p.parse_args()

    server = RemoteAudioServer(host=S.REMOTE_HOST, port=args.port, token=S.REMOTE_TOKEN, accept_audio=False)
    link = RobotLink(server)
    server.start()

    root = tk.Tk()
    root.title("Robofriend - Robot")
    root.geometry("1150x800")
    tabs = ttk.Notebook(root)
    tabs.pack(fill="both", expand=True)
    RobotTab(tabs, root, link, args.floorplan)
    root.mainloop()


if __name__ == "__main__":
    main()
