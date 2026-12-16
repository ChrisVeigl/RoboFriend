"""
Graphical user interface (Tkinter, part of Python).

    left:   settings - mood, speaker, language model, speech, camera,
            skills, remote devices (changes apply immediately)
    right:  tabs - Conversation (chat, typed input, push-to-talk button),
            Memory (entries with facts, conversations and photos),
            Robot (robot_tab.py: live map, driving, map upload),
            Live view (live_tab.py: the real robot's camera, face, ears,
            sounds; only while its Raspberry Pi answers), Log

The assistant runs its input loop in a background thread and reports what
happens through Assistant.events; the GUI picks the events up from a queue.
"""

import base64
import os
import queue
import signal
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

from . import settings as S
from .audio_effects import ROBOT_PRESETS
from .personality import MOODS

MOOD_COLORS = {"grumpy": "#0e93b8", "neutral": "#4a78c8", "happy": "#d0409a"}
STATE_STYLE = {
    "idle": ("Ready", "#2e7d32"),
    "listening": ("Listening...", "#1565c0"),
    "processing": ("Thinking...", "#ef6c00"),
    "speaking": ("Speaking...", "#6a1b9a"),
}

USER_COLOR = "#1b5e20"
SYSTEM_COLOR = "#777777"
ACTION_COLOR = "#8d6e00"

# Widget classes that Tk operates with SPACE while they have the focus.
SPACE_WIDGET_CLASSES = ("Button", "Checkbutton", "Radiobutton", "Menubutton", "Listbox",
                        "TButton", "TCheckbutton", "TRadiobutton", "TMenubutton", "Treeview")


# ============================================================
# Helpers
# ============================================================

def jpeg_to_photo(data, max_size):
    """JPEG bytes -> tk.PhotoImage scaled to max_size (longest side), or None."""

    try:
        import cv2
        import numpy as np

        image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return None

        h, w = image.shape[:2]
        scale = min(1.0, max_size / max(h, w))
        if scale < 1.0:
            image = cv2.resize(image, (int(w * scale), int(h * scale)), interpolation=cv2.INTER_AREA)

        ok, png = cv2.imencode(".png", image)
        return tk.PhotoImage(data=base64.b64encode(png.tobytes())) if ok else None

    except Exception as error:  # noqa: BLE001
        print("[GUI] Cannot show image:", repr(error))
        return None


class _StdoutTee:
    """Copies console output into a queue for the Log tab."""

    def __init__(self, original, sink):
        self.original = original
        self.sink = sink

    def write(self, text):
        if self.original is not None:
            try:
                self.original.write(text)
            except Exception:  # noqa: BLE001
                pass
        if text:
            self.sink.put(("log", {"text": text}))

    def flush(self):
        if self.original is not None:
            self.original.flush()

    def __getattr__(self, name):
        return getattr(self.original, name)


class _ScrollFrame(ttk.Frame):
    """Vertically scrollable frame (settings panel)."""

    def __init__(self, parent, width):

        super().__init__(parent)

        self.canvas = tk.Canvas(self, width=width, highlightthickness=0)
        bar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas)

        self.inner.bind("<Configure>",
                        lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        window = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(window, width=e.width))
        self.canvas.configure(yscrollcommand=bar.set)

        self.canvas.pack(side="left", fill="both", expand=True)
        bar.pack(side="right", fill="y")

        # Mouse wheel only while the pointer is over the panel.
        self.inner.bind("<Enter>", lambda e: self.canvas.bind_all("<MouseWheel>", self._wheel))
        self.inner.bind("<Leave>", lambda e: self.canvas.unbind_all("<MouseWheel>"))

    def _wheel(self, event):
        self.canvas.yview_scroll(int(-event.delta / 120), "units")


# ============================================================
# Main window
# ============================================================

class AssistantGui:

    def __init__(self, assistant, info, ptt_key=None):
        """
        info: dict with display information from the start script
              (mode, mic, text_lang, remote_port, vad, ...).
        ptt_key: inputs.GuiPttKey for push-to-talk from the window, or None.
        """

        self.assistant = assistant
        self.info = info
        self.ptt_key = ptt_key
        self.events = queue.Queue()
        self.photos = []                    # keep PhotoImages alive (chat)
        self.memory_photos = []             # (memory tab)
        self.memory_rows = {}               # treeview item -> (category, name)
        self.selected_entry = None          # (category, name) shown in the details
        self.selected_keys = []             # all selected entries (Ctrl+click)

        self.root = tk.Tk()
        self.root.title(f"{assistant.personality.name} - Voice Assistant")
        self.root.geometry("1320x840")
        self.root.minsize(980, 620)

        style = ttk.Style(self.root)
        style.configure("Section.TLabelframe.Label", font=("Segoe UI", 10, "bold"))
        style.configure("Status.TLabel", font=("Segoe UI", 11, "bold"))

        self._build_status_bar()

        paned = ttk.PanedWindow(self.root, orient="horizontal")
        paned.pack(fill="both", expand=True, padx=6, pady=(0, 6))

        self.settings_panel = _ScrollFrame(paned, width=330)
        paned.add(self.settings_panel, weight=0)

        self.tabs = ttk.Notebook(paned)
        paned.add(self.tabs, weight=1)

        self._build_settings(self.settings_panel.inner)
        self._build_conversation_tab()
        self._build_memory_tab()
        self.robot_tab = None
        if assistant.robot is not None:
            from .robot_tab import RobotTab
            self.robot_tab = RobotTab(self.tabs, self.root, assistant.robot, S.ROBOT_FLOORPLAN_DIR)
        self.live_tab = None
        if assistant.pi is not None:
            from .live_tab import LiveTab
            self.live_tab = LiveTab(self.tabs, self.root, assistant, assistant.pi, assistant.robot)
        self._build_log_tab()

        assistant.events = lambda kind, data: self.events.put((kind, data))
        sys.stdout = _StdoutTee(sys.stdout, self.events)

        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.bind_all("<KeyPress-space>", self._space_down, add="+")
        self.root.bind_all("<KeyRelease-space>", self._space_up, add="+")

        # SPACE is the talk key: a button, check box or list that has the
        # focus must not react to it as well (Tk would press it again with
        # every key repeat: the STOP button blinked and stopped the robot).
        if self.ptt_key is not None:
            for widget_class in SPACE_WIDGET_CLASSES:
                for sequence in ("<KeyPress-space>", "<KeyRelease-space>"):
                    self.root.bind_class(widget_class, sequence, lambda e: None)

        # CTRL+C in the console closes the window (Tk needs regular wake-ups
        # so Python can handle the signal).
        signal.signal(signal.SIGINT, lambda *_: self.root.after(0, self.close))

        self._refresh_status()
        self.refresh_memory()
        self.root.after(100, self._poll_events)
        self.root.after(1000, self._poll_slow)

    # --------------------------------------------------------
    # Status bar
    # --------------------------------------------------------

    def _build_status_bar(self):

        bar = ttk.Frame(self.root, padding=(10, 6))
        bar.pack(fill="x")

        self.state_label = tk.Label(bar, text="Ready", fg="white", bg="#2e7d32",
                                    font=("Segoe UI", 11, "bold"), padx=12, pady=3)
        self.state_label.pack(side="left")

        self.mood_label = tk.Label(bar, text="", fg="white", font=("Segoe UI", 11, "bold"),
                                   padx=12, pady=3)
        self.mood_label.pack(side="left", padx=8)

        self.speaker_label = ttk.Label(bar, text="", style="Status.TLabel")
        self.speaker_label.pack(side="left", padx=8)

        ttk.Label(bar, text=f"{self.info.get('mode', '')}   |   model {S.OLLAMA_MODEL}",
                  foreground="#555").pack(side="right")

    def _refresh_status(self):

        a = self.assistant
        text, color = STATE_STYLE.get(a.state, (a.state, "#555"))
        self.state_label.configure(text=text, bg=color)

        mood = a.personality.mood
        self.mood_label.configure(text=f"Mood: {mood}", bg=MOOD_COLORS[mood])
        self.mood_var.set(mood)

        self.speaker_label.configure(text=f"Talking to: {a.speaker or 'unknown'}")
        self.speaker_var.set(a.speaker or "")

    # --------------------------------------------------------
    # Settings panel
    # --------------------------------------------------------

    def _section(self, parent, title):
        frame = ttk.LabelFrame(parent, text=title, padding=8, style="Section.TLabelframe")
        frame.pack(fill="x", padx=4, pady=4)
        frame.columnconfigure(1, weight=1)
        return frame

    @staticmethod
    def _row(frame, row, label, widget, hint=None):
        ttk.Label(frame, text=label).grid(row=row, column=0, sticky="w", pady=2, padx=(0, 6))
        widget.grid(row=row, column=1, sticky="ew", pady=2)
        if hint:
            ttk.Label(frame, text=hint, foreground="#777", wraplength=290).grid(
                row=row + 1, column=0, columnspan=2, sticky="w")

    def _spin(self, frame, start, end, step, value, command, width=8):
        var = tk.StringVar(value=str(value))
        spin = ttk.Spinbox(frame, from_=start, to=end, increment=step, textvariable=var,
                           width=width, command=lambda: self._apply_number(var, command))
        spin.bind("<Return>", lambda e: self._apply_number(var, command))
        spin.bind("<FocusOut>", lambda e: self._apply_number(var, command))
        return spin

    @staticmethod
    def _apply_number(var, command):
        try:
            command(float(var.get()))
        except ValueError:
            pass

    def _build_settings(self, parent):

        a = self.assistant
        p = a.personality

        # ---- mood ----
        f = self._section(parent, "Mood")
        self.mood_var = tk.StringVar(value=p.mood)
        moods = ttk.Frame(f)
        moods.grid(row=0, column=0, columnspan=2, sticky="w")
        for mood in MOODS:
            tk.Radiobutton(moods, text=mood, value=mood, variable=self.mood_var,
                           indicatoron=False, width=9, pady=3, selectcolor=MOOD_COLORS[mood],
                           command=lambda: a.set_mood(self.mood_var.get())).pack(side="left", padx=2)

        initial = ttk.Combobox(f, values=MOODS, state="readonly", width=10)
        initial.set(p.initial_mood)
        initial.bind("<<ComboboxSelected>>", lambda e: setattr(p, "initial_mood", initial.get()))
        self._row(f, 1, "Start mood", initial)

        self._row(f, 2, "Drift after", self._spin(
            f, 0, 50, 1, p.drift_messages, lambda v: setattr(p, "drift_messages", int(v))),
            "neutral messages back to the start mood (0 = never)")

        buttons = ttk.Frame(f)
        buttons.grid(row=4, column=0, columnspan=2, sticky="ew", pady=(6, 0))
        ttk.Button(buttons, text="New conversation", command=self._new_conversation).pack(side="left")
        ttk.Button(buttons, text="Reload personality", command=self._reload_personality).pack(
            side="left", padx=4)

        # ---- speaker ----
        f = self._section(parent, "Speaker")
        self.speaker_var = tk.StringVar(value=a.speaker or "")
        entry = ttk.Entry(f, textvariable=self.speaker_var)
        self._row(f, 0, "Name", entry)
        entry.bind("<Return>", lambda e: self._set_speaker())
        buttons = ttk.Frame(f)
        buttons.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(4, 0))
        ttk.Button(buttons, text="Set", command=self._set_speaker).pack(side="left")
        ttk.Button(buttons, text="Unknown", command=lambda: self._set_speaker(clear=True)).pack(
            side="left", padx=4)

        # ---- language model ----
        f = self._section(parent, "Language model")
        b = a.brain
        self._row(f, 0, "Model", ttk.Label(f, text=S.OLLAMA_MODEL))

        self.temp_label = ttk.Label(f, text=f"{b.options['temperature']:.2f}", width=5)
        temp = ttk.Scale(f, from_=0.0, to=1.5, value=b.options["temperature"],
                         command=lambda v: self._set_temperature(float(v)))
        self._row(f, 1, "Temperature", temp)
        self.temp_label.grid(row=1, column=2, padx=(4, 0))

        self._row(f, 2, "Max. answer", self._spin(
            f, 100, 2000, 50, b.options["num_predict"],
            lambda v: b.options.__setitem__("num_predict", int(v))), "tokens per answer")
        self._row(f, 4, "History", self._spin(
            f, 2, 40, 2, b.history_max, lambda v: setattr(b, "history_max", int(v))),
            "messages sent with each request")
        self._row(f, 6, "Pause", self._spin(
            f, 30, 3600, 30, S.CONVERSATION_TIMEOUT_SECONDS,
            lambda v: setattr(S, "CONVERSATION_TIMEOUT_SECONDS", int(v))),
            "seconds until a new conversation starts")

        # ---- speech ----
        f = self._section(parent, "Speech")
        self._row(f, 0, "Input", ttk.Label(f, text=self.info.get("mode", ""), wraplength=200))
        self._row(f, 1, "Microphone", ttk.Label(f, text=self.info.get("mic", "-"), wraplength=200))

        if a.stt is not None:
            recog = ttk.Combobox(f, values=["auto"] + sorted(a.tts.voices), state="readonly", width=8)
            recog.set(a.stt.language or "auto")
            recog.bind("<<ComboboxSelected>>", lambda e: setattr(
                a.stt, "language", None if recog.get() == "auto" else recog.get()))
            self._row(f, 2, "Recognition", recog)

            self.switch_label = ttk.Label(f, text=f"{a.stt.switch_confidence:.2f}", width=5)
            switch = ttk.Scale(f, from_=0.5, to=0.99, value=a.stt.switch_confidence,
                               command=lambda v: self._set_switch(float(v)))
            self._row(f, 8, "Lang. switch", switch,
                      "confidence needed to change the language (higher = stays longer)")
            self.switch_label.grid(row=8, column=2, padx=(4, 0))

        self.text_lang = ttk.Combobox(f, values=sorted(a.tts.voices), state="readonly", width=8)
        self.text_lang.set(self.info.get("text_lang", S.DEFAULT_LANGUAGE))
        self._row(f, 3, "Typed text", self.text_lang)

        preset = ttk.Combobox(f, values=list(ROBOT_PRESETS), state="readonly", width=8)
        preset.set(a.tts.preset)
        preset.bind("<<ComboboxSelected>>", lambda e: setattr(a.tts, "preset", preset.get()))
        self._row(f, 4, "Robot voice", preset)

        self.mute_var = tk.BooleanVar(value=a.mute)
        ttk.Checkbutton(f, text="Mute this computer", variable=self.mute_var,
                        command=lambda: setattr(a, "mute", self.mute_var.get())).grid(
            row=5, column=0, columnspan=2, sticky="w", pady=2)

        if self.info.get("vad"):
            self.vad_label = ttk.Label(f, text=f"{S.SILENCE_THRESHOLD:.3f}", width=6)
            vad = ttk.Scale(f, from_=0.002, to=0.06, value=S.SILENCE_THRESHOLD,
                            command=lambda v: self._set_vad(float(v)))
            self._row(f, 6, "Voice level", vad, "VAD: microphone level counted as speech")
            self.vad_label.grid(row=6, column=2, padx=(4, 0))

        # ---- camera and skills ----
        f = self._section(parent, "Camera and skills")
        self.camera_var = tk.BooleanVar(value=a.camera_enabled)
        if a.camera is None:
            cam_text = " (not available)"
        elif a.camera.index is None:
            cam_text = " (robot only)"
        else:
            cam_text = f" (webcam {a.camera.index})"
        cam = ttk.Checkbutton(f, text="Camera" + cam_text,
                              variable=self.camera_var,
                              command=lambda: a.set_camera_enabled(self.camera_var.get()))
        cam.grid(row=0, column=0, columnspan=2, sticky="w")
        if a.camera is None:
            cam.state(["disabled"])

        self.skills_var = tk.BooleanVar(value=a.skills_enabled)
        sk = ttk.Checkbutton(f, text="Skills (REST calls)", variable=self.skills_var,
                             command=lambda: a.set_skills_enabled(self.skills_var.get()))
        sk.grid(row=1, column=0, columnspan=2, sticky="w")
        if a.skills is None:
            sk.state(["disabled"])

        self.devices_label = ttk.Label(f, text="", foreground="#555", wraplength=290)
        self.devices_label.grid(row=2, column=0, columnspan=2, sticky="w", pady=(2, 4))
        self._update_devices_label()
        ttk.Button(f, text="Reload skills.yaml", command=self._reload_skills).grid(
            row=3, column=0, columnspan=2, sticky="w")

        row = 5
        if a.pi is not None:
            self.pi_host_var = tk.StringVar(value=a.pi.host)
            host = ttk.Entry(f, textvariable=self.pi_host_var, width=16)
            host.bind("<Return>", lambda e: a.pi.set_host(self.pi_host_var.get()))
            host.bind("<FocusOut>", lambda e: a.pi.set_host(self.pi_host_var.get()))
            self._row(f, row, "Robot address", host)
            self.pi_label = ttk.Label(f, text="", foreground="#555")
            self.pi_label.grid(row=row + 1, column=0, columnspan=2, sticky="w")
            row += 2
            if hasattr(a.camera, "use_robot"):
                self.robot_cam_var = tk.BooleanVar(value=a.camera.use_robot)
                ttk.Checkbutton(f, text="Pictures from the robot camera (when online)",
                                variable=self.robot_cam_var,
                                command=lambda: setattr(a.camera, "use_robot", self.robot_cam_var.get())).grid(
                    row=row, column=0, columnspan=2, sticky="w")
                row += 1
        else:
            self.pi_label = None

        self.drive_var = tk.BooleanVar(value=a.robot_skill is not None and a.robot_skill.enabled)
        dr = ttk.Checkbutton(f, text="Driving by voice (robot)", variable=self.drive_var,
                             command=lambda: a.set_robot_skill_enabled(self.drive_var.get()))
        dr.grid(row=4, column=0, columnspan=2, sticky="w", pady=(4, 0))
        if a.robot_skill is None:
            dr.state(["disabled"])

        # ---- remote devices ----
        f = self._section(parent, "Remote devices")
        if a.remote is None:
            ttk.Label(f, text="disabled (start with --remote)", foreground="#777").grid(
                row=0, column=0, columnspan=2, sticky="w")
            self.clients_list = None
        else:
            self._row(f, 0, "Port", ttk.Label(f, text=str(self.info.get("remote_port", ""))))
            playback = ttk.Combobox(f, values=["local_input", "always", "never"], state="readonly",
                                    width=11)
            playback.set(a.local_playback)
            playback.bind("<<ComboboxSelected>>",
                          lambda e: setattr(a, "local_playback", playback.get()))
            self._row(f, 1, "Play on PC", playback)
            ttk.Label(f, text="Connected:").grid(row=2, column=0, sticky="nw", pady=(4, 0))
            self.clients_list = tk.Listbox(f, height=4)
            self.clients_list.grid(row=2, column=1, sticky="ew", pady=(4, 0))

    def _set_temperature(self, value):
        self.assistant.brain.options["temperature"] = round(value, 2)
        self.temp_label.configure(text=f"{value:.2f}")

    def _set_switch(self, value):
        self.assistant.stt.switch_confidence = round(value, 2)
        self.switch_label.configure(text=f"{value:.2f}")

    def _set_vad(self, value):
        S.SILENCE_THRESHOLD = value
        self.vad_label.configure(text=f"{value:.3f}")

    def _update_devices_label(self):
        skills = self.assistant.skills
        self.devices_label.configure(
            text=("Devices: " + ", ".join(skills.devices)) if skills else "No skills loaded.")

    def _in_background(self, func, *args, on_error_title=None):
        """
        Run func in a thread. With on_error_title, a returned text (= problem)
        is shown in a message box.
        """

        def run():
            result = func(*args)
            if on_error_title and isinstance(result, str):
                self.root.after(0, lambda: messagebox.showinfo(on_error_title, result,
                                                               parent=self.root))

        threading.Thread(target=run, daemon=True).start()

    def _new_conversation(self):
        self._in_background(self.assistant.new_conversation)

    def _set_speaker(self, clear=False):
        name = "" if clear else self.speaker_var.get().strip()
        self._in_background(self.assistant.set_speaker_manually, name)

    def _reload_personality(self):
        try:
            self.assistant.personality.reload()
            print("[GUI] personality.yaml reloaded.")
        except Exception as error:  # noqa: BLE001
            messagebox.showerror("personality.yaml", str(error))

    def _reload_skills(self):
        from .skills import SkillManager
        try:
            self.assistant.skills = SkillManager(S.SKILLS_FILE, S.SMART_HOME)
        except Exception as error:  # noqa: BLE001
            messagebox.showerror("skills.yaml", str(error))
            return
        self.assistant.set_skills_enabled(self.skills_var.get())
        self._update_devices_label()

    # --------------------------------------------------------
    # Conversation tab
    # --------------------------------------------------------

    def _build_conversation_tab(self):

        tab = ttk.Frame(self.tabs)
        self.tabs.add(tab, text="Conversation")

        # Input row and hint are packed first (at the bottom), so they stay
        # visible when the window gets small.
        hint_label = ttk.Label(tab, foreground="#777")
        hint_label.pack(side="bottom", anchor="w", padx=6, pady=(0, 4))
        row = ttk.Frame(tab)
        row.pack(side="bottom", fill="x", padx=4, pady=(0, 4))

        frame = ttk.Frame(tab)
        frame.pack(fill="both", expand=True, padx=4, pady=4)

        self.chat = tk.Text(frame, wrap="word", state="disabled", font=("Segoe UI", 11),
                            padx=10, pady=8, spacing1=2, spacing3=6, cursor="arrow")
        bar = ttk.Scrollbar(frame, orient="vertical", command=self.chat.yview)
        self.chat.configure(yscrollcommand=bar.set)
        self.chat.pack(side="left", fill="both", expand=True)
        bar.pack(side="right", fill="y")

        self.chat.tag_configure("meta", foreground="#999999", font=("Segoe UI", 8))
        self.chat.tag_configure("user", foreground=USER_COLOR, font=("Segoe UI", 11, "bold"))
        for mood, color in MOOD_COLORS.items():
            self.chat.tag_configure(f"robot_{mood}", foreground=color)
        self.chat.tag_configure("system", foreground=SYSTEM_COLOR, font=("Segoe UI", 9, "italic"))
        self.chat.tag_configure("action", foreground=ACTION_COLOR, font=("Segoe UI", 9))

        # ---- input row ----
        if self.ptt_key is not None:
            self.ptt_button = tk.Button(row, text="Hold to talk", width=14, bg="#e3f2fd",
                                        relief="raised", font=("Segoe UI", 10, "bold"))
            self.ptt_button.pack(side="left", padx=(0, 8))
            self.ptt_button.bind("<ButtonPress-1>", lambda e: self._ptt(True))
            self.ptt_button.bind("<ButtonRelease-1>", lambda e: self._ptt(False))

        self.input_var = tk.StringVar()
        entry = ttk.Entry(row, textvariable=self.input_var, font=("Segoe UI", 11))
        entry.pack(side="left", fill="x", expand=True)
        entry.bind("<Return>", lambda e: self._send_text())
        ttk.Button(row, text="Send", command=self._send_text).pack(side="left", padx=4)
        ttk.Button(row, text="Clear view", command=self._clear_chat).pack(side="left")

        hint = "Type a message and press ENTER."
        if self.ptt_key is not None:
            hint = "Hold the button (or SPACE, except while typing in a text field) to talk. " + hint
        hint_label.configure(text=hint)

        self._chat_add("system", f"{self.assistant.personality.name} is ready. "
                                 f"Mood: {self.assistant.personality.mood}.")

    def _chat_add(self, tag, text, meta=None):

        at_end = self.chat.yview()[1] > 0.98

        self.chat.configure(state="normal")
        if meta:
            self.chat.insert("end", meta + "\n", "meta")
        self.chat.insert("end", text + "\n", tag)
        self.chat.configure(state="disabled")

        if at_end:                         # don't jump while the user reads older messages
            self.chat.see("end")

    def _chat_image(self, jpeg):

        photo = jpeg_to_photo(jpeg, 240)
        if photo is None:
            return

        self.photos.append(photo)
        self.chat.configure(state="normal")
        self.chat.image_create("end", image=photo, padx=4, pady=4)
        self.chat.insert("end", "\n")
        self.chat.configure(state="disabled")
        self.chat.see("end")

    def _clear_chat(self):
        self.chat.configure(state="normal")
        self.chat.delete("1.0", "end")
        self.chat.configure(state="disabled")
        self.photos.clear()

    def _send_text(self):

        text = self.input_var.get().strip()
        if not text:
            return

        self.input_var.set("")
        self._in_background(self.assistant.handle_text, text, self.text_lang.get(), None, "typed")

    # ---- push-to-talk from the window ----

    def _ptt(self, pressed):
        if self.ptt_key is not None:
            self.ptt_key.pressed = pressed
            self.ptt_button.configure(relief="sunken" if pressed else "raised",
                                      bg="#90caf9" if pressed else "#e3f2fd")

    def _space_down(self, event):
        if isinstance(event.widget, (tk.Entry, ttk.Entry, ttk.Spinbox, ttk.Combobox)) \
                or (isinstance(event.widget, tk.Text) and event.widget is not self.chat):
            return
        self._ptt(True)

    def _space_up(self, event):
        if self.ptt_key is not None and self.ptt_key.pressed:
            self._ptt(False)

    # --------------------------------------------------------
    # Memory tab
    # --------------------------------------------------------

    def _build_memory_tab(self):

        tab = ttk.Frame(self.tabs)
        self.tabs.add(tab, text="Memory")

        bar = ttk.Frame(tab)
        bar.pack(fill="x", padx=4, pady=4)

        ttk.Label(bar, text="Show").pack(side="left")
        self.mem_filter = ttk.Combobox(bar, values=["all", "person", "place", "object", "note"],
                                       state="readonly", width=8)
        self.mem_filter.set("all")
        self.mem_filter.pack(side="left", padx=4)
        self.mem_filter.bind("<<ComboboxSelected>>", lambda e: self.refresh_memory())

        ttk.Label(bar, text="Search").pack(side="left", padx=(8, 0))
        self.mem_search = tk.StringVar()
        search = ttk.Entry(bar, textvariable=self.mem_search, width=18)
        search.pack(side="left", padx=4)
        search.bind("<KeyRelease>", lambda e: self.refresh_memory())

        ttk.Button(bar, text="Refresh", command=self.refresh_memory).pack(side="left", padx=4)
        tk.Button(bar, text="Purge all...", command=self._purge_memory, fg="white", bg="#c62828",
                  activebackground="#8e0000", activeforeground="white", relief="flat",
                  padx=8).pack(side="right", padx=(8, 0))
        ttk.Button(bar, text="Open folder", command=self._open_memory_folder).pack(side="right")

        # Actions for the selected entries (also in the right-click menu of the list).
        actions = ttk.Frame(tab)
        actions.pack(fill="x", padx=4, pady=(0, 4))
        ttk.Button(actions, text="Set as speaker", command=self._entry_as_speaker).pack(side="left")
        ttk.Button(actions, text="Rename...", command=self._rename_entry).pack(side="left", padx=4)
        self.merge_button = ttk.Button(actions, text="Merge selected...",
                                       command=self._merge_entries)
        self.merge_button.pack(side="left")
        self.merge_button.state(["disabled"])
        ttk.Button(actions, text="Delete entry...", command=self._delete_entry).pack(
            side="left", padx=4)
        ttk.Button(actions, text="Condense all...", command=self._condense_all).pack(side="right")
        ttk.Label(actions, text="Ctrl+click: select several entries to merge them",
                  foreground="#999", font=("Segoe UI", 8)).pack(side="left", padx=8)

        paned = ttk.PanedWindow(tab, orient="horizontal")
        paned.pack(fill="both", expand=True, padx=4, pady=(0, 4))

        # ---- list of entries ----
        left = ttk.Frame(paned)
        paned.add(left, weight=1)

        columns = ("category", "facts", "photos", "updated")
        # extended: Ctrl+click / Shift+click select several entries (to merge them)
        self.mem_tree = ttk.Treeview(left, columns=columns, selectmode="extended")
        self.mem_tree.heading("#0", text="Name")
        self.mem_tree.column("#0", width=150)
        for col, width in zip(columns, (65, 40, 50, 115)):
            self.mem_tree.heading(col, text=col.capitalize())
            self.mem_tree.column(col, width=width, anchor="w")
        tree_bar = ttk.Scrollbar(left, orient="vertical", command=self.mem_tree.yview)
        self.mem_tree.configure(yscrollcommand=tree_bar.set)
        self.mem_tree.pack(side="left", fill="both", expand=True)
        tree_bar.pack(side="right", fill="y")
        self.mem_tree.bind("<<TreeviewSelect>>", lambda e: self._show_entry())
        self.mem_tree.bind("<Button-3>", self._entry_menu)

        # ---- details ----
        right = ttk.Frame(paned, padding=(8, 0, 0, 0))
        paned.add(right, weight=2)

        self.mem_title = ttk.Label(right, text="Select an entry", font=("Segoe UI", 13, "bold"))
        self.mem_title.pack(anchor="w")
        self.mem_dates = ttk.Label(right, text="", foreground="#777")
        self.mem_dates.pack(anchor="w", pady=(0, 6))

        facts = ttk.LabelFrame(right, text="Facts", padding=6)
        facts.pack(fill="x")
        self.facts_text = tk.Text(facts, height=7, wrap="word", state="disabled", cursor="arrow",
                                  font=("Segoe UI", 10), padx=6, pady=4, spacing3=3)
        self.facts_text.pack(fill="x")
        self.facts_text.tag_configure("date", foreground="#999", font=("Segoe UI", 8))
        self.facts_text.tag_configure("selected", background="#cfe3ff")
        self.facts_text.tag_configure("important", foreground="#b26a00")
        self.facts_text.bind("<Button-1>", self._select_fact)
        self.facts_text.bind("<Double-Button-1>", lambda e: (self._select_fact(e), self._edit_fact()))
        self.facts_text.bind("<Button-3>", self._fact_menu)
        self.selected_fact = None
        row = ttk.Frame(facts)
        row.pack(fill="x", pady=(4, 0))
        self.new_fact = tk.StringVar()
        fact_entry = ttk.Entry(row, textvariable=self.new_fact)
        fact_entry.pack(side="left", fill="x", expand=True)
        fact_entry.bind("<Return>", lambda e: self._add_fact())
        ttk.Button(row, text="Add fact", command=self._add_fact).pack(side="left", padx=4)
        ttk.Button(row, text="★ Move to top", command=self._fact_to_top).pack(side="left")
        ttk.Button(row, text="Delete fact", command=self._delete_fact).pack(side="left", padx=4)
        ttk.Button(row, text="Condense facts", command=self._condense_entry).pack(side="left")
        ttk.Label(facts, text="Click a fact to select it, right-click or double-click to edit it. "
                              "★ = important: always told to the model, first.",
                  foreground="#999", font=("Segoe UI", 8)).pack(anchor="w")

        convs = ttk.LabelFrame(right, text="Conversations", padding=6)
        convs.pack(fill="both", expand=True, pady=6)
        self.conv_text = tk.Text(convs, height=8, wrap="word", state="disabled",
                                 font=("Segoe UI", 10), padx=6, pady=4)
        conv_bar = ttk.Scrollbar(convs, orient="vertical", command=self.conv_text.yview)
        self.conv_text.configure(yscrollcommand=conv_bar.set)
        self.conv_text.pack(side="left", fill="both", expand=True)
        conv_bar.pack(side="right", fill="y")
        self.conv_text.tag_configure("date", foreground="#777", font=("Segoe UI", 8))
        self.conv_text.bind("<Button-3>", self._conversation_menu)
        self.conv_text.bind("<Double-Button-1>", self._conversation_menu_edit)

        photos = ttk.LabelFrame(right, text="Photos (click to enlarge)", padding=6)
        photos.pack(fill="x", pady=(6, 0), before=convs)     # below the facts, always visible

        buttons = ttk.Frame(photos)
        buttons.pack(fill="x", pady=(0, 4))
        self.add_camera_button = ttk.Button(buttons, text="Add photo (camera)",
                                            command=self._add_photo_camera)
        self.add_camera_button.pack(side="left")
        if self.assistant.camera is None:
            self.add_camera_button.state(["disabled"])
        ttk.Button(buttons, text="Add photo (file)...", command=self._add_photo_file).pack(
            side="left", padx=4)
        self.photo_count = ttk.Label(buttons, text="", foreground="#777")
        self.photo_count.pack(side="right")

        # Horizontally scrolling strip: an entry can have many photos.
        self.photo_canvas = tk.Canvas(photos, height=168, highlightthickness=0)
        photo_bar = ttk.Scrollbar(photos, orient="horizontal", command=self.photo_canvas.xview)
        self.photo_canvas.configure(xscrollcommand=photo_bar.set)
        self.photo_canvas.pack(fill="x")
        photo_bar.pack(fill="x")
        self.photo_row = ttk.Frame(self.photo_canvas)
        self.photo_canvas.create_window(0, 0, window=self.photo_row, anchor="nw")
        self.photo_row.bind("<Configure>", lambda e: self.photo_canvas.configure(
            scrollregion=self.photo_canvas.bbox("all")))

    def refresh_memory(self):

        entries = self.assistant.memory.snapshot()
        category = self.mem_filter.get()
        search = self.mem_search.get().strip().lower()

        self.mem_tree.delete(*self.mem_tree.get_children())
        self.memory_rows.clear()
        selected_item = None
        keep = set(self.selected_keys)
        reselect = []

        for entry in sorted(entries, key=lambda e: e["updated"], reverse=True):

            if category != "all" and entry["category"] != category:
                continue
            text = " ".join([entry["name"]] + [f["text"] for f in entry["facts"]]
                            + [c["summary"] for c in entry.get("conversations", [])]).lower()
            if search and search not in text:
                continue

            item = self.mem_tree.insert("", "end", text=entry["name"], values=(
                entry["category"], len(entry["facts"]), len(entry["images"]), entry["updated"]))
            key = (entry["category"], entry["name"])
            self.memory_rows[item] = key
            if key == self.selected_entry:
                selected_item = item
            if key in keep:
                reselect.append(item)

        self.tabs.tab(1, text=f"Memory ({len(entries)})")

        if selected_item:
            self.mem_tree.selection_set(reselect if selected_item in reselect else selected_item)
            self.mem_tree.focus(selected_item)
            self.mem_tree.see(selected_item)
        self._show_entry()

    def _entry(self):
        if self.selected_entry is None:
            return None
        return self.assistant.memory.find(self.selected_entry[1], self.selected_entry[0])

    def _show_entry(self):

        previous = (self.selected_entry, self.selected_fact)
        selection = self.mem_tree.selection()
        if selection:
            self.selected_keys = [self.memory_rows[i] for i in selection if i in self.memory_rows]
            # Details: the entry clicked last (focus), if it is selected.
            focus = self.mem_tree.focus()
            self.selected_entry = self.memory_rows.get(focus if focus in selection else selection[0])
        else:
            self.selected_keys = [self.selected_entry] if self.selected_entry else []

        self.merge_button.state(["!disabled" if len(self.selected_keys) > 1 else "disabled"])

        entry = self._entry()

        self.selected_fact = None
        self.facts_text.configure(state="normal")
        self.facts_text.delete("1.0", "end")
        self.conv_text.configure(state="normal")
        self.conv_text.delete("1.0", "end")
        for child in self.photo_row.winfo_children():
            child.destroy()
        self.memory_photos.clear()

        self.photo_count.configure(text="")

        if entry is None:
            self.mem_title.configure(text="Select an entry")
            self.mem_dates.configure(text="")
            self.conv_text.configure(state="disabled")
            self.facts_text.configure(state="disabled")
            return

        self.mem_title.configure(text=f"{entry['category'].capitalize()}: {entry['name']}")
        dates = f"created {entry['created']}   updated {entry['updated']}"
        if entry.get("last_seen"):
            dates += f"   last seen {entry['last_seen']}"
        self.mem_dates.configure(text=dates)

        for index, fact in enumerate(entry["facts"]):
            if fact.get("important"):
                self.facts_text.insert("end", "★ " + fact["text"], (f"fact{index}", "important"))
            else:
                self.facts_text.insert("end", "• " + fact["text"], f"fact{index}")
            self.facts_text.insert("end", f"   {fact['date']}\n", ("date", f"fact{index}"))
        if not entry["facts"]:
            self.facts_text.insert("end", "No facts yet.", "date")
        self.facts_text.configure(state="disabled")

        # Same entry redrawn: keep the selected fact.
        if previous[0] == self.selected_entry and previous[1] is not None                 and previous[1] < len(entry["facts"]):
            self._highlight_fact(previous[1])

        conversations = entry.get("conversations", [])
        for index in reversed(range(len(conversations))):      # newest first
            conv, tag = conversations[index], f"conv{index}"
            self.conv_text.insert("end", conv["date"] + "\n", ("date", tag))
            self.conv_text.insert("end", conv["summary"] + "\n", tag)
            self.conv_text.insert("end", "\n")
        if not entry.get("conversations"):
            self.conv_text.insert("end", "No conversations yet.", "date")
        self.conv_text.configure(state="disabled")

        if not entry["images"]:
            ttk.Label(self.photo_row, text="No photos.", foreground="#777").pack(anchor="w")
        else:
            count = len(entry["images"])
            self.photo_count.configure(text=f"{count} photo{'s' if count > 1 else ''}")

        for index, item in enumerate(entry["images"]):

            cell = ttk.Frame(self.photo_row)
            cell.pack(side="left", padx=3, anchor="n")

            try:
                with open(self.assistant.memory.image_path(item), "rb") as f:
                    data = f.read()
                photo = jpeg_to_photo(data, 130)
            except OSError:
                data, photo = None, None

            if photo is None:
                tk.Label(cell, text="(file missing)", width=16, height=7, bd=1,
                         relief="solid", fg="#999").pack()
            else:
                self.memory_photos.append(photo)
                label = tk.Label(cell, image=photo, cursor="hand2", bd=1, relief="solid")
                label.pack()
                label.bind("<Button-1>",
                           lambda e, d=data, i=index, it=item: self._open_photo(d, i, it))

            foot = ttk.Frame(cell)
            foot.pack(fill="x")
            ttk.Label(foot, text=item["date"][:10], foreground="#777",
                      font=("Segoe UI", 8)).pack(side="left")
            tk.Button(foot, text="\u2715", fg="#c62828", relief="flat", padx=4, pady=0,
                      cursor="hand2", command=lambda i=index, it=item: self._delete_photo(i, it)
                      ).pack(side="right")

        self.photo_canvas.xview_moveto(0)

    def _open_photo(self, data, index, item):

        key = self.selected_entry
        window = tk.Toplevel(self.root)
        window.title(f"{key[1]} - {item['date']}")

        photo = jpeg_to_photo(data, 720)
        label = tk.Label(window, image=photo)
        label.image = photo
        label.pack(padx=6, pady=6)

        row = ttk.Frame(window)
        row.pack(fill="x", padx=6, pady=(0, 6))
        ttk.Label(row, text=item["file"], foreground="#777").pack(side="left")

        def delete():
            if self._delete_photo(index, item, parent=window):
                window.destroy()

        ttk.Button(row, text="Remove from memory", command=delete).pack(side="right")
        ttk.Button(row, text="Close", command=window.destroy).pack(side="right", padx=4)

    def _delete_photo(self, index, item, parent=None):
        """Delete one photo (and its file) after asking. Returns True if deleted."""

        key = self.selected_entry
        if not key or not messagebox.askyesno(
                "Delete photo", f"Delete this photo of '{key[1]}' ({item['date']})?\n\n"
                "The other photos are kept.", parent=parent or self.root):
            return False

        # Check the index still points to the same photo (memory may have changed).
        entry = self.assistant.memory.find(key[1], key[0])
        if entry is None or index >= len(entry["images"]) or entry["images"][index] != item:
            self.refresh_memory()
            return False

        self.assistant.memory.delete_item(key[0], key[1], "images", index)
        self.refresh_memory()
        return True

    def _add_photo_camera(self):
        if self.selected_entry:
            self._in_background(self.assistant.add_photo, *self.selected_entry,
                                on_error_title="Add photo")

    def _add_photo_file(self):

        if not self.selected_entry:
            return

        path = filedialog.askopenfilename(
            parent=self.root, title=f"Add photo to '{self.selected_entry[1]}'",
            filetypes=[("Images", "*.jpg *.jpeg *.png *.bmp *.webp *.tif *.tiff"),
                       ("All files", "*.*")])
        if not path:
            return

        # Any image format -> JPEG, limited to the camera size.
        try:
            import cv2
            import numpy as np
            with open(path, "rb") as f:
                image = cv2.imdecode(np.frombuffer(f.read(), np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError("unknown image format")
            h, w = image.shape[:2]
            scale = min(1.0, S.CAMERA_MAX_SIZE / max(h, w))
            if scale < 1.0:
                image = cv2.resize(image, (int(w * scale), int(h * scale)),
                                   interpolation=cv2.INTER_AREA)
            ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, S.CAMERA_JPEG_QUALITY])
            if not ok:
                raise ValueError("cannot encode JPEG")
        except Exception as error:  # noqa: BLE001
            messagebox.showerror("Add photo", f"Cannot read the image:\n{error}", parent=self.root)
            return

        self._in_background(self.assistant.add_photo, *self.selected_entry, jpeg.tobytes(),
                            on_error_title="Add photo")

    def _condense_entry(self):

        if not self.selected_entry:
            return

        entry = self._entry()
        if entry is None or len(entry["facts"]) < 2:
            messagebox.showinfo("Condense facts", "Nothing to condense: less than two facts.",
                                parent=self.root)
            return

        # Runs the language model: a few seconds. The result comes as memory event.
        self._in_background(self.assistant.condense_entry, *self.selected_entry,
                            on_error_title="Condense facts")

    def _condense_all(self):
        if messagebox.askyesno(
                "Condense all", "Let the language model merge the facts of every entry "
                "with two or more facts?\n\nmemory.json.bak keeps the previous state."):
            self._in_background(self.assistant.condense_all)

    # ---- right-click menus and text editing ----

    def _popup(self, event, items):
        """Context menu: items = [(label, command)] or None for a separator."""

        menu = tk.Menu(self.root, tearoff=0)
        for item in items:
            if item is None:
                menu.add_separator()
            else:
                menu.add_command(label=item[0], command=item[1])
        try:
            menu.tk_popup(event.x_root, event.y_root)
        finally:
            menu.grab_release()

    def _edit_dialog(self, title, text, height=4):
        """Small window with a multi-line text field. Returns the new text or None."""

        window = tk.Toplevel(self.root)
        window.title(title)
        window.transient(self.root)
        window.resizable(True, False)
        result = {}

        field = tk.Text(window, width=60, height=height, wrap="word", font=("Segoe UI", 10),
                        padx=6, pady=4, undo=True)
        field.insert("1.0", text)
        field.pack(fill="both", expand=True, padx=8, pady=8)
        field.focus_set()
        field.tag_add("sel", "1.0", "end-1c")

        def ok(event=None):
            result["text"] = field.get("1.0", "end").strip()
            window.destroy()
            return "break"

        row = ttk.Frame(window)
        row.pack(fill="x", padx=8, pady=(0, 8))
        ttk.Label(row, text="Enter = save, Shift+Enter = new line, Esc = cancel",
                  foreground="#999", font=("Segoe UI", 8)).pack(side="left")
        ttk.Button(row, text="Cancel", command=window.destroy).pack(side="right")
        ttk.Button(row, text="Save", command=ok).pack(side="right", padx=4)
        field.bind("<Return>", ok)
        field.bind("<Shift-Return>", lambda e: None)
        window.bind("<Escape>", lambda e: window.destroy())

        window.update_idletasks()
        window.geometry(f"+{self.root.winfo_rootx() + 200}+{self.root.winfo_rooty() + 150}")
        window.grab_set()
        self.root.wait_window(window)

        new = result.get("text")
        return new if new and new != text.strip() else None

    def _entry_menu(self, event):

        item = self.mem_tree.identify_row(event.y)
        if not item:
            return
        if item not in self.mem_tree.selection():
            self.mem_tree.selection_set(item)
        self.mem_tree.focus(item)
        self._show_entry()

        count = len(self.selected_keys)
        items = []
        if count > 1:
            items += [(f"Merge {count} entries...", self._merge_entries), None,
                      (f"Delete {count} entries...", self._delete_entry)]
        else:
            items += [("Rename...", self._rename_entry),
                      ("Condense facts", self._condense_entry)]
            if self.selected_entry and self.selected_entry[0] == "person":
                items.append(("Set as speaker", self._entry_as_speaker))
            items += [None, ("Delete entry...", self._delete_entry)]
        self._popup(event, items)

    def _fact_menu(self, event):

        self._select_fact(event)
        if self.selected_fact is None:
            return
        entry = self._entry()
        important = (entry is not None and self.selected_fact < len(entry["facts"])
                     and entry["facts"][self.selected_fact].get("important"))
        items = [("Edit fact...", self._edit_fact)]
        if self.selected_fact > 0 or not important:
            items.append(("★ Move to top (important)", self._fact_to_top))
        if important:
            items.append(("Not important any more", self._fact_normal))
        items += [None, ("Delete fact", self._delete_fact)]
        self._popup(event, items)

    def _edit_fact(self):

        entry = self._entry()
        index = self.selected_fact
        if entry is None or index is None or index >= len(entry["facts"]):
            return

        text = self._edit_dialog(f"Edit fact - {entry['name']}", entry["facts"][index]["text"], 3)
        if text:
            self.assistant.memory.edit_text(*self.selected_entry, "facts", index, text)
            self.refresh_memory()

    def _conversation_at(self, event):
        for tag in self.conv_text.tag_names(f"@{event.x},{event.y}"):
            if tag.startswith("conv"):
                return int(tag[4:])
        return None

    def _conversation_menu(self, event):

        index = self._conversation_at(event)
        if index is None:
            return
        self._popup(event, [
            ("Edit summary...", lambda: self._edit_conversation(index)),
            ("Delete summary", lambda: self._delete_conversation(index))])

    def _conversation_menu_edit(self, event):
        index = self._conversation_at(event)
        if index is not None:
            self._edit_conversation(index)
        return "break"

    def _edit_conversation(self, index):

        entry = self._entry()
        if entry is None or index >= len(entry.get("conversations", [])):
            return

        conv = entry["conversations"][index]
        text = self._edit_dialog(f"Edit conversation summary - {conv['date']}", conv["summary"], 6)
        if text:
            self.assistant.memory.edit_text(*self.selected_entry, "conversations", index, text)
            self.refresh_memory()

    def _delete_conversation(self, index):
        if self.selected_entry and messagebox.askyesno(
                "Delete summary", "Delete this conversation summary?", parent=self.root):
            self.assistant.memory.delete_item(*self.selected_entry, "conversations", index)
            self.refresh_memory()

    # ---- merging entries ----

    def _merge_entries(self):

        memory = self.assistant.memory
        entries = [memory.find(name, category) for category, name in self.selected_keys]
        entries = [e for e in entries if e is not None]
        if len(entries) < 2:
            return

        window = tk.Toplevel(self.root)
        window.title(f"Merge {len(entries)} entries")
        window.transient(self.root)
        frame = ttk.Frame(window, padding=12)
        frame.pack(fill="both", expand=True)

        ttk.Label(frame, text="All facts, conversations and photos are combined in one entry.\n"
                              "Keep the name and category of:").pack(anchor="w", pady=(0, 6))

        focus = self.selected_entry if self.selected_entry in self.selected_keys else None
        choice = tk.IntVar(value=next((i for i, e in enumerate(entries)
                                       if (e["category"], e["name"]) == focus), 0))
        for i, e in enumerate(entries):
            ttk.Radiobutton(frame, variable=choice, value=i, text=(
                f"{e['name']}  ({e['category']}: {len(e['facts'])} facts, "
                f"{len(e.get('conversations', []))} conversations, {len(e['images'])} photos)")
            ).pack(anchor="w", padx=8)

        ttk.Label(frame, text="New name (optional):").pack(anchor="w", pady=(10, 2))
        new_name = tk.StringVar()
        ttk.Entry(frame, textvariable=new_name, width=40).pack(anchor="w", padx=8)

        facts = len({f["text"].strip().lower() for e in entries for f in e["facts"]})
        ttk.Label(frame, foreground="#777", text=(
            f"Result: {facts} facts (duplicates removed), "
            f"{sum(len(e['images']) for e in entries)} photos. "
            "memory.json.bak keeps the state before merging.")).pack(anchor="w", pady=(10, 0))

        def merge():

            target = entries[choice.get()]
            key = (target["category"], target["name"])
            merged_names = {e["name"].lower() for e in entries}
            keys = [(e["category"], e["name"]) for e in entries]
            window.destroy()

            if memory.merge(keys, key) is None:
                messagebox.showerror("Merge", "Merging failed.", parent=self.root)
                return

            name = new_name.get().strip()
            if name and name != key[1]:
                if memory.rename(*key, name):
                    key = (key[0], name)
                else:
                    messagebox.showwarning("Merge", f"Merged, but the name '{name}' is already "
                                           "used - kept the old name.", parent=self.root)

            # The robot was talking to one of the merged persons: now it is the merged one.
            speaker = self.assistant.speaker
            if key[0] == "person" and speaker and speaker.lower() in merged_names \
                    and speaker != key[1]:
                self._in_background(self.assistant.set_speaker_manually, key[1])

            self.selected_entry, self.selected_keys = key, [key]
            self.refresh_memory()

        row = ttk.Frame(frame)
        row.pack(fill="x", pady=(12, 0))
        ttk.Button(row, text="Cancel", command=window.destroy).pack(side="right")
        ttk.Button(row, text="Merge", command=merge).pack(side="right", padx=4)

        window.update_idletasks()
        window.geometry(f"+{self.root.winfo_rootx() + 200}+{self.root.winfo_rooty() + 150}")
        window.grab_set()

    def _select_fact(self, event):

        self.facts_text.tag_remove("selected", "1.0", "end")
        self.selected_fact = None

        for tag in self.facts_text.tag_names(f"@{event.x},{event.y}"):
            if tag.startswith("fact"):
                self.selected_fact = int(tag[4:])
                start, end = self.facts_text.tag_ranges(tag)[:2]
                self.facts_text.tag_add("selected", start, end)
        return "break"

    def _add_fact(self):
        text = self.new_fact.get().strip()
        if self.selected_entry and text:
            self.assistant.memory.remember(self.selected_entry[0], self.selected_entry[1], text)
            self.new_fact.set("")
            self.refresh_memory()

    def _highlight_fact(self, index):
        """Select facts[index] again after the list was redrawn."""
        ranges = self.facts_text.tag_ranges(f"fact{index}")
        if ranges:
            self.facts_text.tag_add("selected", ranges[0], ranges[1])
            self.selected_fact = index

    def _fact_to_top(self):
        if self.selected_entry and self.selected_fact is not None:
            self.assistant.memory.set_important(*self.selected_entry, self.selected_fact, True)
            self.selected_fact = 0                  # stays selected at its new place
            self.refresh_memory()

    def _fact_normal(self):
        if self.selected_entry and self.selected_fact is not None:
            self.assistant.memory.set_important(*self.selected_entry, self.selected_fact, False)
            self.selected_fact = None
            self.refresh_memory()

    def _delete_fact(self):
        if self.selected_entry and self.selected_fact is not None:
            self.assistant.memory.delete_item(*self.selected_entry, "facts", self.selected_fact)
            self.selected_fact = None
            self.refresh_memory()

    def _delete_entry(self):

        keys = self.selected_keys or ([self.selected_entry] if self.selected_entry else [])
        if not keys:
            return

        names = ", ".join(f"{c} '{n}'" for c, n in keys)
        if not messagebox.askyesno("Delete entry", f"Forget {names}?\n\n"
                                   "Their facts, conversations and photos are deleted."):
            return

        for key in keys:
            self.assistant.memory.forget(*key)
        self.selected_entry, self.selected_keys = None, []
        self.refresh_memory()

    def _rename_entry(self):
        if not self.selected_entry:
            return
        name = simpledialog.askstring("Rename", "New name:", initialvalue=self.selected_entry[1],
                                      parent=self.root)
        if name and self.assistant.memory.rename(*self.selected_entry, name):
            self.selected_entry = (self.selected_entry[0], name.strip())
            self.refresh_memory()

    def _entry_as_speaker(self):
        if self.selected_entry and self.selected_entry[0] == "person":
            self._in_background(self.assistant.set_speaker_manually, self.selected_entry[1])

    def _purge_memory(self):

        entries = len(self.assistant.memory.entries)

        if not messagebox.askyesno(
                "Purge all memories",
                f"Delete ALL {entries} memory entries, all stored photos and the current "
                "conversation history?\n\nThe robot will not remember anybody or anything. "
                "This cannot be undone.",
                icon="warning", default="no"):
            return

        clear_chat = messagebox.askyesno("Purge all memories", "Also clear the conversation view?")

        self.selected_entry = None
        if clear_chat:
            self._clear_chat()

        self._in_background(self.assistant.purge_memory)

    def _open_memory_folder(self):
        os.makedirs(S.MEMORY_DIR, exist_ok=True)
        if sys.platform == "win32":
            os.startfile(S.MEMORY_DIR)  # noqa: S606
        else:
            subprocess.Popen(["xdg-open", S.MEMORY_DIR])

    # --------------------------------------------------------
    # Log tab
    # --------------------------------------------------------

    def _build_log_tab(self):

        tab = ttk.Frame(self.tabs)
        self.tabs.add(tab, text="Log")

        self.log = tk.Text(tab, wrap="word", state="disabled", font=("Consolas", 9),
                           bg="#1e1e1e", fg="#d4d4d4", padx=6, pady=4)
        bar = ttk.Scrollbar(tab, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=bar.set)
        self.log.pack(side="left", fill="both", expand=True)
        bar.pack(side="right", fill="y")

    def _log_add(self, text):

        at_end = self.log.yview()[1] > 0.98
        self.log.configure(state="normal")
        self.log.insert("end", text)

        lines = int(self.log.index("end-1c").split(".")[0])
        if lines > 5000:
            self.log.delete("1.0", f"{lines - 5000}.0")

        self.log.configure(state="disabled")
        if at_end:
            self.log.see("end")

    # --------------------------------------------------------
    # Events from the assistant (polled in the GUI thread)
    # --------------------------------------------------------

    def _poll_events(self):

        log_text = []
        memory_changed = False

        try:
            for _ in range(500):
                kind, data = self.events.get_nowait()

                if kind == "log":
                    log_text.append(data["text"])
                    continue

                if kind == "user":
                    who = data.get("speaker") or "You"
                    self._chat_add("user", data["text"],
                                   f"{time.strftime('%H:%M:%S')}  {who}  ({data['source']}, {data['lang']})")

                elif kind == "robot":
                    self._chat_add(f"robot_{data['mood']}", data["text"],
                                   f"{time.strftime('%H:%M:%S')}  {self.assistant.personality.name}"
                                   f"  ({data['mood']})")

                elif kind == "image":
                    self._chat_image(data["jpeg"])

                elif kind == "mood":
                    reason = {"kind": "you were kind", "rude": "you were rude",
                              "neutral": "calmed down", "manual": "set by hand",
                              "reset": "new conversation"}.get(data["reason"], data["reason"])
                    self._chat_add("system", f"Mood: {data['old']} → {data['mood']} ({reason})")

                elif kind == "action":
                    self._chat_add("action", "⚙ " + data["text"])

                elif kind == "speaker":
                    if data.get("name"):
                        self._chat_add("system", f"Talking to {data['name']}"
                                                 + (" (known)" if data.get("known") else ""))

                elif kind == "system":
                    self._chat_add("system", data["text"])

                elif kind == "memory":
                    memory_changed = True

                self._refresh_status()

        except queue.Empty:
            pass

        if log_text:
            self._log_add("".join(log_text))
        if memory_changed:
            self.refresh_memory()

        self.root.after(100, self._poll_events)

    def _poll_slow(self):

        if self.pi_label is not None:
            pi = self.assistant.pi
            self.pi_label.configure(text=f"Robot (Raspberry Pi): {'online' if pi.online else 'offline'}",
                                    foreground="#2e7d32" if pi.online else "#777")

        if self.clients_list is not None:
            clients = [f"{name} ({role})" for name, role in self.assistant.remote.clients()]
            if list(self.clients_list.get(0, "end")) != clients:
                self.clients_list.delete(0, "end")
                for c in clients or []:
                    self.clients_list.insert("end", c)

        self.root.after(1000, self._poll_slow)

    # --------------------------------------------------------
    # Run / close
    # --------------------------------------------------------

    def run(self, worker):
        """worker: function running the input loop (started in a background thread)."""

        def guarded():
            try:
                worker()
            except Exception as error:  # noqa: BLE001
                import traceback
                traceback.print_exc()
                print("[ERROR] Input loop stopped:", repr(error))

        threading.Thread(target=guarded, name="input-loop", daemon=True).start()
        self.chat.focus_set()

        try:
            self.root.mainloop()
        finally:
            sys.stdout = sys.stdout.original if isinstance(sys.stdout, _StdoutTee) else sys.stdout
            self.assistant.events = None

    def close(self):
        print("\nClosing...")
        self.root.destroy()
