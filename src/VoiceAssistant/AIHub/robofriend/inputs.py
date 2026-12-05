"""
Input loops: where the user's messages come from.

  run_push_to_talk  hold SPACE on this computer (default)
  run_vad           automatic voice activity detection (--vad)
  run_remote_only   only remote devices (--remote-only)
  run_text          typed messages (--text), handy for testing
  run_idle          GUI without microphone: only remote devices and timeouts

Every loop also serves remote devices (if enabled) and lets the assistant
end a conversation after a long pause.
"""

import queue
import sys
import threading
import time
from collections import deque

import numpy as np

from . import settings as S


# ============================================================
# MICROPHONE
# ============================================================

class Microphone:

    def __init__(self, device=None):

        self.device = device
        self.queue = queue.Queue(maxsize=S.AUDIO_QUEUE_BLOCKS)

    def _callback(self, indata, frames, time_info, status):

        if status:
            print("[AUDIO STATUS]", status)

        try:
            self.queue.put_nowait(indata.copy())
        except queue.Full:
            pass                      # drop audio rather than grow memory

    def stream(self):

        import sounddevice as sd

        return sd.InputStream(device=self.device, samplerate=S.SAMPLE_RATE,
                              channels=S.CHANNELS, dtype="float32",
                              blocksize=S.BLOCK_SIZE, callback=self._callback)

    def read(self, timeout):
        try:
            return self.queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def clear(self):
        """Discard audio captured while processing and speaking."""
        while True:
            try:
                self.queue.get_nowait()
            except queue.Empty:
                break


def _process(assistant, mic, blocks):
    assistant.handle_audio(np.concatenate(list(blocks), axis=0).reshape(-1))
    mic.clear()


def _minimum_blocks():
    return int(S.MIN_SPEECH_DURATION * S.SAMPLE_RATE / S.BLOCK_SIZE)


def _maximum_blocks():
    return int(S.MAX_RECORDING_SECONDS * S.SAMPLE_RATE / S.BLOCK_SIZE)


# ============================================================
# PUSH-TO-TALK KEY (Windows)
# ============================================================

class _PttKey:

    def __init__(self):

        import ctypes
        import msvcrt

        self._user32 = ctypes.windll.user32
        self._kernel32 = ctypes.windll.kernel32
        self._msvcrt = msvcrt

    def down(self):
        """True while SPACE is physically held down."""

        if not (self._user32.GetAsyncKeyState(S.PTT_VK) & 0x8000):
            return False

        if S.PTT_REQUIRE_CONSOLE_FOCUS:
            if self._kernel32.GetConsoleWindow() != self._user32.GetForegroundWindow():
                return False

        return True

    def drain(self):
        """Throw away the spaces the console collected while the key was held."""
        while self._msvcrt.kbhit():
            self._msvcrt.getwch()


class GuiPttKey:
    """Push-to-talk state set by the GUI (button held or SPACE in the window)."""

    def __init__(self):
        self.pressed = False

    def down(self):
        return self.pressed

    def drain(self):
        pass


def run_push_to_talk(assistant, mic, key=None):

    key = key or _PttKey()
    minimum = _minimum_blocks()

    recording = deque(maxlen=_maximum_blocks())
    pre_roll = deque(maxlen=S.PTT_PRE_ROLL_BLOCKS)

    active = False        # recording (key held)
    armed = True          # a new press only counts after the key was released
    tail_left = None      # blocks still to record after the release

    with mic.stream():

        print("Microphone ready. Hold SPACE to talk.\n")

        while True:

            # Short timeout: key changes are noticed between audio blocks.
            chunk = mic.read(0.02)
            down = key.down()

            # ---- idle: waiting for the key ----
            if not active:

                key.drain()

                if assistant.poll_remote():
                    pre_roll.clear()
                    mic.clear()
                    armed = not key.down()
                    print("\nHold SPACE to talk...")
                    continue

                assistant.tick()

                if chunk is not None:
                    pre_roll.append(chunk)

                if not down:
                    armed = True
                elif armed:
                    active = True
                    tail_left = None
                    recording.clear()
                    recording.extend(pre_roll)
                    assistant.set_state("listening")
                    print("[Recording... release SPACE when done]")

                continue

            # ---- recording: key held, plus a short tail after release ----
            if chunk is not None:
                recording.append(chunk)

            if down:
                tail_left = None
            elif tail_left is None:
                tail_left = S.PTT_RELEASE_TAIL_BLOCKS
            elif chunk is not None:
                tail_left -= 1

            released = tail_left is not None and tail_left <= 0
            too_long = len(recording) * S.BLOCK_SIZE / S.SAMPLE_RATE >= S.MAX_RECORDING_SECONDS

            if not (released or too_long):
                continue

            active = False
            armed = False      # holding past the limit must not re-trigger
            tail_left = None

            if too_long:
                print("[Maximum recording length reached]")

            if len(recording) >= minimum:
                _process(assistant, mic, recording)
            else:
                assistant.set_state("idle")
                print("[Too short - ignored. Hold SPACE while speaking.]")

            recording.clear()
            pre_roll.clear()
            mic.clear()
            key.drain()

            print("\nHold SPACE to talk...")


# ============================================================
# AUTOMATIC VOICE ACTIVITY DETECTION
# ============================================================

def run_vad(assistant, mic):

    minimum = _minimum_blocks()
    silence_limit = int(S.SILENCE_DURATION * S.SAMPLE_RATE / S.BLOCK_SIZE)

    recording = deque(maxlen=_maximum_blocks())
    pre_roll = deque(maxlen=S.PRE_ROLL_BLOCKS)

    speaking = False
    silence_blocks = 0

    with mic.stream():

        print("Microphone ready. Listening...\n")

        while True:

            chunk = mic.read(0.05)

            if not speaking:
                if assistant.poll_remote():
                    pre_roll.clear()
                    mic.clear()
                    print("\nListening again...")
                    continue
                assistant.tick()

            if chunk is None:
                continue

            level = np.sqrt(np.mean(chunk ** 2))

            if not speaking:

                pre_roll.append(chunk)

                if level > S.SILENCE_THRESHOLD:
                    speaking = True
                    silence_blocks = 0
                    recording.clear()
                    recording.extend(pre_roll)     # audio just before the speech
                    assistant.set_state("listening")
                    print("[Listening...]")

                continue

            recording.append(chunk)
            silence_blocks = 0 if level > S.SILENCE_THRESHOLD else silence_blocks + 1

            too_long = len(recording) * S.BLOCK_SIZE / S.SAMPLE_RATE >= S.MAX_RECORDING_SECONDS

            if silence_blocks >= silence_limit or too_long:

                speaking = False
                silence_blocks = 0

                if len(recording) >= minimum:
                    _process(assistant, mic, recording)
                    pre_roll.clear()
                else:
                    assistant.set_state("idle")

                recording.clear()
                print("\nListening again...")


# ============================================================
# REMOTE DEVICES ONLY
# ============================================================

def run_remote_only(assistant):

    print("Waiting for remote devices...\n")

    while True:
        if assistant.poll_remote(timeout=0.5):
            print("\nWaiting for remote devices...")
        else:
            assistant.tick()


def run_idle(assistant):
    """GUI without microphone: serve remote devices, end conversations after pauses."""

    while True:
        if assistant.remote is not None:
            if not assistant.poll_remote(timeout=0.5):
                assistant.tick()
        else:
            time.sleep(0.5)
            assistant.tick()


# ============================================================
# TYPED TEXT
# ============================================================

def run_text(assistant, lang):
    """
    Read messages from the keyboard (or a pipe). Remote devices keep
    working at the same time. "quit" or end of input ends the program.
    """

    lines = queue.Queue()

    def reader():
        for line in sys.stdin:
            lines.put(line.rstrip("\r\n"))
        lines.put(None)                   # end of input

    threading.Thread(target=reader, name="stdin", daemon=True).start()

    print(f"Type a message and press ENTER (language: {lang}). 'quit' ends.\n")
    print("> ", end="", flush=True)

    while True:

        try:
            text = lines.get(timeout=0.2)
        except queue.Empty:
            if not assistant.poll_remote():
                assistant.tick()
            continue

        if text is None or text.strip().lower() in ("quit", "exit"):
            return

        if not text.strip():
            print("> ", end="", flush=True)
            continue

        print(f"\n[YOU] {text}")
        assistant.handle_text(text.strip(), lang)
        print("\n> ", end="", flush=True)
