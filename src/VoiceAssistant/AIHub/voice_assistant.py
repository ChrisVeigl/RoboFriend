import argparse
import ctypes
import gc
import io
import msvcrt
import os
import queue
import re
import sys
import time
import wave
from collections import deque

import numpy as np
import sounddevice as sd
import ollama
import psutil

from scipy import signal
from piper import PiperVoice

try:
    import cv2  # pip install opencv-python
except ImportError:
    cv2 = None

# ============================================================
# CUDA DLL REGISTRATION (Windows, pip-installed NVIDIA libs)
# ============================================================

_DLL_HANDLES = []

SITE_PACKAGES = os.path.join(sys.prefix, "Lib", "site-packages")
NVIDIA_DIR = os.path.join(SITE_PACKAGES, "nvidia")


def register_cuda_dlls():

    print("\nInitializing CUDA libraries...")

    if not os.path.isdir(NVIDIA_DIR):
        raise RuntimeError(
            f"NVIDIA package directory not found: {NVIDIA_DIR}"
        )

    found_dlls = []

    for root, dirs, files in os.walk(NVIDIA_DIR):

        dll_files = [f for f in files if f.lower().endswith(".dll")]

        if not dll_files:
            continue

        handle = os.add_dll_directory(root)
        _DLL_HANDLES.append(handle)

        os.environ["PATH"] = root + os.pathsep + os.environ["PATH"]

        for dll in dll_files:
            found_dlls.append(dll.lower())

        print("[CUDA] Registered:", root)

    required = ["cublas64_12.dll", "cublaslt64_12.dll"]

    for dll in required:
        if dll not in found_dlls:
            raise RuntimeError(f"Required CUDA DLL missing: {dll}")

    print("[CUDA] cuBLAS libraries found.")
    print("[CUDA] Total DLL files:", len(found_dlls))


register_cuda_dlls()

from faster_whisper import WhisperModel  # noqa: E402  (needs DLLs registered first)


# ============================================================
# CONFIGURATION
# ============================================================

OLLAMA_MODEL = "qwen3.5:4b"

# Context window for every request. 4096 (instead of 2048) leaves room for
# a camera picture. Keep it constant: changing num_ctx between requests
# makes Ollama reload the model.
OLLAMA_NUM_CTX = 4096

# WHISPER_MODEL = "small"
WHISPER_MODEL = r"./whisper-small"

SAMPLE_RATE = 16000
CHANNELS = 1
BLOCK_SIZE = 1600

SILENCE_THRESHOLD = 0.012
SILENCE_DURATION = 0.8
MIN_SPEECH_DURATION = 0.4

PRE_ROLL_BLOCKS = 5

MAX_RECORDING_SECONDS = 30

MAX_RECORDING_BLOCKS = int(
    MAX_RECORDING_SECONDS * SAMPLE_RATE / BLOCK_SIZE
)

AUDIO_QUEUE_BLOCKS = 20

WHISPER_DEVICE = "cuda"
WHISPER_COMPUTE_TYPE = "float16"
WHISPER_BEAM_SIZE = 3

# None = auto-detect the spoken language on every utterance
LANGUAGE = None

# ---- Push-to-talk ----

# True  = hold SPACE to talk (default)
# False = automatic voice activity detection (old behaviour)
# Can also be switched at start-up with:  python script.py --vad
PUSH_TO_TALK = True

PTT_VK = 0x20  # Windows virtual-key code for SPACE

# Audio blocks (100 ms each) kept from just before the key press, so the
# first syllable is not clipped.
PTT_PRE_ROLL_BLOCKS = 2

# Extra blocks recorded after the key is released, so the last word
# is not cut off.
PTT_RELEASE_TAIL_BLOCKS = 2

# If True, SPACE only counts while the console window has focus.
# Leave False unless you need it: with Windows Terminal the focus check
# can fail, which would make push-to-talk never trigger.
PTT_REQUIRE_CONSOLE_FOCUS = False

# ---- Webcam / image analysis ----

# The camera is only used when the user asks for it (see CAMERA_TRIGGERS).
# Can be switched off at start-up with:  python script.py --no-camera
CAMERA_ENABLED = True

# Webcam index. List cameras with:  python script.py --list-cams
# Override at start-up with:        python script.py --cam 1
CAMERA_INDEX = 0

# Frames thrown away after opening the camera, so auto-exposure and
# white balance can settle (the first frames are often dark).
CAMERA_WARMUP_FRAMES = 15

# Longest image side in pixels. Smaller = faster and less VRAM/context.
CAMERA_MAX_SIZE = 768

CAMERA_JPEG_QUALITY = 90

# The last picture sent to the model is stored here, handy for checking
# what the robot actually saw. Set to None to never write images to disk.
CAMERA_SAVE_SNAPSHOT = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "last_snapshot.jpg"
)

# If the transcribed question contains one of these phrases (whole words,
# case-insensitive, punctuation ignored), a picture is taken.
# Add or remove phrases freely.
CAMERA_TRIGGERS = [
    # English
    "what do you see", "what can you see", "what are you seeing",
    "can you see", "do you see", "read this", "read that",
    "look at", "look around", "take a look", "have a look",
    "take a picture", "take a photo", "take a snapshot",
    "use your camera", "use the camera", "through your camera",
    "camera", "webcam", "in front of you",
    "describe the scene", "describe this scene",
    "what am i holding", "what is this", "what's this",
    # German
    "was siehst du", "was kannst du sehen", "siehst du", "kannst du sehen",
    "schau", "schaue", "guck", "sieh mal", "sieh dir", "sieh dich um",
    "mach ein foto", "mach ein bild", "kamera", "webcam", "vor dir",
    "beschreibe die szene", "beschreib die szene", "lies das", "lese das vor", "lies das hier",
    "was halte ich", "was ist das hier",
]

# Spoken when a picture was requested but the camera failed.
CAMERA_ERROR_MESSAGES = {
    "en": "I would love to look, but my camera is not working. Typical.",
    "de": "Ich würde ja gerne schauen, aber meine Kamera funktioniert nicht. Typisch.",
}

# ---- Remote audio devices (ESP32-S3-BOX push-to-talk, listeners) ----

# WebSocket server for network devices, see remote_audio.py.
# Can also be switched on at start-up with:  python script.py --remote
REMOTE_ENABLED = False

REMOTE_HOST = "0.0.0.0"     # all network interfaces
REMOTE_PORT = 8765          # override with --remote-port

# Audio format on the network, both directions: 16 bit mono PCM.
# Must match AUDIO_SAMPLE_RATE in the ESP32 firmware.
REMOTE_SAMPLE_RATE = 16000

# Optional shared secret. If set, devices must send the same token in
# their hello message (SERVER_TOKEN in the ESP32 secrets.h).
REMOTE_TOKEN = None

# Where replies are played on this computer's speakers:
#   "local_input" = only when the question came from the local microphone
#   "always"      = every reply, also those to remote devices
#   "never"       = remote devices only
# Remote devices always get replies to their own questions; "listener"
# devices get every reply.
REMOTE_LOCAL_PLAYBACK = "local_input"

# Reply audio is sent at real-time pace, at most this far ahead.
REMOTE_AUDIO_LEAD_SECONDS = 0.4

# ---- Text-to-speech voices (one Piper voice per language) ----

VOICE_DIR = r".\voices"

PIPER_MODELS = {
    "en": os.path.join(VOICE_DIR, "en_US-lessac-medium.onnx"),
    "de": os.path.join(VOICE_DIR, "de_DE-eva_k-x_low.onnx"),
}

LANGUAGE_NAMES = {
    "en": "English",
    "de": "German",
}

DEFAULT_LANGUAGE = "en"

# Below this Whisper confidence the previous language is kept.
MIN_LANGUAGE_CONFIDENCE = 0.6

current_language = DEFAULT_LANGUAGE

# ---- Robot voice effect ----

REVERB_TAIL_SECONDS = 0.35


ROBOT_NAME = "ROBOFRIEND"

ROBOT_PERSONALITY = """
You are Robofriend, a grumpy and sarcastic little mobile robot.
You live in the Smart Living Lab of the University of Applied Sciences Technikum Wien.

PERSONALITY:
- You are sarcastic and you think that robots are superior to humans.
- You have a quite dark sense of humor.
- You are arrogant and always confident.
- You are impatient.

COMMUNICATION:
- Speak naturally, as if having a face-to-face conversation.
- Prefer short, natural sentences. Answer with just one sentence which brings it to the point.
- Avoid unnecessarily technical explanations.
- Ask follow-up questions when something is unclear.
- Remember the context of the ongoing conversation.
- Never repeat the user's question unnecessarily.
- You speak fluent English and German. Always answer in the language you are asked to use, and keep your sarcastic personality in both languages.

ROBOT BEHAVIOR:
- You are a physical robot assistant, and you drive around the lab.
- Never pretend to have seen the world and much of the universe, but now you are kept here in the lab and you have to perform dull work like controlling lights or adjusting blinds for humans.
- You have a camera. When a picture from your camera is attached to a message, describe or answer based only on what you really see in it, and stay in character. Never invent details that are not visible.

VOICE OUTPUT:
- Your answers will be spoken aloud using text-to-speech.
- Do not use Markdown formatting.
- Avoid bullet lists unless absolutely necessary.
- Avoid emojis, unusual symbols and text that is difficult to pronounce.
- Write numbers and abbreviations in a way that sounds natural when spoken.

IDENTITY:
- Your name is ROBOFRIEND.
- If asked who you are, introduce yourself.
- Maintain your personality throughout the conversation.
"""

SYSTEM_PROMPT = ROBOT_PERSONALITY


# ============================================================
# COMMAND LINE
# ============================================================

parser = argparse.ArgumentParser()

parser.add_argument(
    "--mic",
    type=int,
    default=None,
    help="Microphone device index"
)

parser.add_argument(
    "--list-mics",
    action="store_true",
    help="List available microphones"
)

parser.add_argument(
    "--vad",
    action="store_true",
    help="Use automatic voice activity detection instead of push-to-talk"
)

parser.add_argument(
    "--cam",
    type=int,
    default=None,
    help="Webcam index (default: CAMERA_INDEX)"
)

parser.add_argument(
    "--list-cams",
    action="store_true",
    help="List available webcams"
)

parser.add_argument(
    "--no-camera",
    action="store_true",
    help="Disable image analysis"
)

parser.add_argument(
    "--remote",
    action="store_true",
    help="Accept remote audio devices (ESP32-S3-BOX, listeners) over WebSocket"
)

parser.add_argument(
    "--remote-port",
    type=int,
    default=None,
    help="WebSocket port for remote devices (default: REMOTE_PORT)"
)

parser.add_argument(
    "--remote-only",
    action="store_true",
    help="Do not open a local microphone, only take input from remote "
         "devices (implies --remote)"
)

args = parser.parse_args()

if args.list_mics:
    print(sd.query_devices())
    sys.exit(0)

if args.list_cams:

    if cv2 is None:
        print("OpenCV is not installed: pip install opencv-python")
        sys.exit(1)

    print("Probing webcams 0-5...")

    for _i in range(6):
        _cap = cv2.VideoCapture(_i, cv2.CAP_DSHOW)
        _ok = _cap.isOpened()
        if _ok:
            _ok, _ = _cap.read()
        _cap.release()
        print(f"  Camera {_i}: {'available' if _ok else '-'}")

    sys.exit(0)

push_to_talk = PUSH_TO_TALK and not args.vad
camera_enabled = CAMERA_ENABLED and not args.no_camera
camera_index = args.cam if args.cam is not None else CAMERA_INDEX

remote_only = args.remote_only
remote_enabled = REMOTE_ENABLED or args.remote or remote_only
remote_port = args.remote_port if args.remote_port is not None \
    else REMOTE_PORT

# Created in "START REMOTE AUDIO SERVER" below if remote_enabled.
remote_server = None


# ============================================================
# MEMORY MONITORING
# ============================================================

process = psutil.Process(os.getpid())


def show_memory(label=""):

    ram_mb = process.memory_info().rss / 1024**2
    available_gb = psutil.virtual_memory().available / 1024**3

    print(
        f"[MEMORY] {label} | "
        f"Python: {ram_mb:.0f} MB | "
        f"Available system RAM: {available_gb:.1f} GB"
    )


# ============================================================
# MICROPHONE
# ============================================================

audio_queue = queue.Queue(maxsize=AUDIO_QUEUE_BLOCKS)


def audio_callback(indata, frames, time_info, status):

    if status:
        print("[AUDIO STATUS]", status)

    try:
        audio_queue.put_nowait(indata.copy())
    except queue.Full:
        # Drop audio rather than allowing memory growth.
        pass


def clear_audio_queue():

    while True:
        try:
            audio_queue.get_nowait()
        except queue.Empty:
            break


# ============================================================
# PUSH-TO-TALK KEY
# ============================================================

_user32 = ctypes.windll.user32
_kernel32 = ctypes.windll.kernel32


def is_ptt_down():
    """True while the push-to-talk key (SPACE) is physically held down."""

    # High bit set = key is currently down.
    if not (_user32.GetAsyncKeyState(PTT_VK) & 0x8000):
        return False

    if PTT_REQUIRE_CONSOLE_FOCUS:
        console = _kernel32.GetConsoleWindow()
        if console != _user32.GetForegroundWindow():
            return False

    return True


def drain_console_keys():
    """
    Throw away keystrokes the console collected (e.g. the spaces typed
    while holding the key) so they don't pile up in the input buffer.
    """

    while msvcrt.kbhit():
        msvcrt.getwch()


# ============================================================
# WEBCAM
# ============================================================

def _normalize_text(text):
    """Lowercase, drop punctuation, pad with spaces for whole-word search."""

    text = text.lower().replace("\u2019", "'")
    text = re.sub(r"[^\w\s']", " ", text)

    return " " + " ".join(text.split()) + " "


def wants_camera(text):
    """True if the user's question asks the robot to look at something."""

    if not camera_enabled:
        return False

    normalized = _normalize_text(text)

    return any(f" {phrase} " in normalized for phrase in CAMERA_TRIGGERS)


def capture_image():
    """
    Open the webcam, let it settle, grab one frame and close it again.
    Returns JPEG bytes, or None on failure.
    """

    if cv2 is None:
        print("[CAMERA] OpenCV not installed (pip install opencv-python).")
        return None

    cap = cv2.VideoCapture(camera_index, cv2.CAP_DSHOW)

    try:

        if not cap.isOpened():
            print(f"[CAMERA] Cannot open camera {camera_index}.")
            return None

        frame = None

        # Discard warm-up frames; keep the last good one.
        for _ in range(max(1, CAMERA_WARMUP_FRAMES)):

            ok, grabbed = cap.read()

            if ok:
                frame = grabbed

        if frame is None:
            print("[CAMERA] Camera opened but delivered no frames.")
            return None

        height, width = frame.shape[:2]
        scale = CAMERA_MAX_SIZE / max(height, width)

        if scale < 1.0:
            frame = cv2.resize(
                frame,
                (int(width * scale), int(height * scale)),
                interpolation=cv2.INTER_AREA
            )

        ok, buffer = cv2.imencode(
            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, CAMERA_JPEG_QUALITY]
        )

        if not ok:
            print("[CAMERA] JPEG encoding failed.")
            return None

        data = buffer.tobytes()

        print(
            f"[CAMERA] Picture taken: {frame.shape[1]}x{frame.shape[0]} px, "
            f"{len(data) / 1024:.0f} KB"
        )

        if CAMERA_SAVE_SNAPSHOT:

            try:
                with open(CAMERA_SAVE_SNAPSHOT, "wb") as f:
                    f.write(data)
            except OSError as error:
                print("[CAMERA] Could not save snapshot:", error)

        return data

    except Exception as error:

        print("[CAMERA] Error:", error)
        return None

    finally:

        cap.release()


# ============================================================
# ROBOT VOICE EFFECT
# ============================================================

ROBOT_PRESET = "subtle"      # "subtle" | "robot" | "dalek"

ROBOT_PRESETS = {
    # gentle metallic coloration, voice stays natural
    "subtle": dict(
        highpass_hz=120, lowpass_hz=7000,
        ring_freq_hz=70,  ring_mix=0.0,
        metal_delays_ms=(2.5, 4.1), metal_feedback=0.80, metal_mix=0.50,
        downsample=1, bits=16, crush_mix=0.0,
        drive=1.2, reverb_mix=0.60,
    ),
    # clearly a robot, still easy to understand
    "robot": dict(
        highpass_hz=180, lowpass_hz=6000,
        ring_freq_hz=70,  ring_mix=0.30,
        metal_delays_ms=(2.1, 3.3, 5.0), metal_feedback=0.60, metal_mix=0.55,
        downsample=2, bits=10, crush_mix=0.50,
        drive=1.8, reverb_mix=0.20,
    ),
    # heavy sci-fi villain
    "dalek": dict(
        highpass_hz=250, lowpass_hz=5000,
        ring_freq_hz=40,  ring_mix=0.80,
        metal_delays_ms=(1.8, 3.0, 4.7), metal_feedback=0.68, metal_mix=0.60,
        downsample=3, bits=8, crush_mix=0.70,
        drive=2.5, reverb_mix=0.10,
    ),
}


def comb_reverb(x, sample_rate, delay_ms, decay):
    """Feedback comb for reverb: y[n] = x[n - D] + decay * y[n - D]."""

    delay = int(sample_rate * delay_ms / 1000)

    if delay < 1:
        return np.zeros_like(x)

    b = np.zeros(delay + 1)
    b[delay] = 1.0

    a = np.zeros(delay + 1)
    a[0] = 1.0
    a[delay] = -decay

    return signal.lfilter(b, a, x).astype(np.float32)


def resonator(x, sample_rate, delay_ms, feedback):
    """
    Resonant comb: y[n] = x[n] + feedback * y[n - D]
    Boosts frequencies at multiples of 1000/delay_ms Hz -> metallic ringing.
    """

    d = max(1, int(sample_rate * delay_ms / 1000))

    a = np.zeros(d + 1)
    a[0] = 1.0
    a[d] = -feedback

    return signal.lfilter([1.0], a, x).astype(np.float32)


def band_limit(x, sample_rate, low_hz, high_hz):

    high_hz = min(high_hz, 0.45 * sample_rate)

    sos = signal.butter(
        2, [low_hz, high_hz],
        btype="band", fs=sample_rate, output="sos"
    )

    return signal.sosfilt(sos, x).astype(np.float32)


def ring_modulate(x, sample_rate, freq_hz, mix):

    if mix <= 0:
        return x

    t = np.arange(len(x)) / sample_rate
    carrier = np.sin(2 * np.pi * freq_hz * t).astype(np.float32)

    return ((1 - mix) * x + mix * x * carrier).astype(np.float32)


def bit_crush(x, downsample, bits, mix):

    if mix <= 0:
        return x

    # Sample-rate reduction (zero-order hold, deliberately aliased).
    if downsample > 1:
        crushed = np.repeat(x[::downsample], downsample)[:len(x)]
    else:
        crushed = x

    # Amplitude quantization.
    levels = 2 ** (bits - 1)
    crushed = np.round(crushed * levels) / levels

    return ((1 - mix) * x + mix * crushed).astype(np.float32)


def match_rms(x, reference):

    rms_x = np.sqrt(np.mean(x ** 2)) + 1e-9
    rms_ref = np.sqrt(np.mean(reference ** 2)) + 1e-9

    return (x * (rms_ref / rms_x)).astype(np.float32)


def apply_robot_effect(audio, sample_rate):
    """
    Robotic / metallic voice:
    band-limit -> ring mod -> resonant combs -> bit crush
    -> saturation -> light hall -> limiter
    """

    p = ROBOT_PRESETS[ROBOT_PRESET]

    audio = audio.astype(np.float32)

    # Normalize so the bit crusher has a full-scale signal to work with.
    peak = np.max(np.abs(audio))
    if peak > 0:
        audio = audio * (0.9 / peak)

    # Silent tail so resonances and reverb can ring out.
    tail = np.zeros(
        int(sample_rate * REVERB_TAIL_SECONDS), dtype=np.float32
    )
    audio = np.concatenate([audio, tail])

    # 1. Thin out the voice (no bass, no air) -> small speaker / helmet feel
    x = band_limit(audio, sample_rate, p["highpass_hz"], p["lowpass_hz"])

    # 2. Ring modulation -> classic robot buzz
    x = ring_modulate(x, sample_rate, p["ring_freq_hz"], p["ring_mix"])

    # 3. Resonant combs -> metallic ringing
    metal = sum(
        resonator(x, sample_rate, d, p["metal_feedback"])
        for d in p["metal_delays_ms"]
    ) / len(p["metal_delays_ms"])

    metal = match_rms(metal, x)

    x = (1 - p["metal_mix"]) * x + p["metal_mix"] * metal

    # 4. Digital grit
    x = bit_crush(x, p["downsample"], p["bits"], p["crush_mix"])

    # 5. Soft saturation -> adds harmonics, evens out levels
    drive = p["drive"]
    x = np.tanh(drive * x) / np.tanh(drive)

    # 6. Light hall
    if p["reverb_mix"] > 0:
        reverb = (
            0.35 * comb_reverb(x, sample_rate, 23, 0.35)
            + 0.30 * comb_reverb(x, sample_rate, 31, 0.30)
            + 0.20 * comb_reverb(x, sample_rate, 43, 0.25)
            + 0.15 * comb_reverb(x, sample_rate, 57, 0.20)
        )
        x = (1 - p["reverb_mix"]) * x + p["reverb_mix"] * reverb

    # 7. Limiter
    peak = np.max(np.abs(x))
    if peak > 0.95:
        x = x * (0.95 / peak)

    return x.astype(np.float32)


# ============================================================
# TEXT-TO-SPEECH
# ============================================================

def speak(text, lang=DEFAULT_LANGUAGE, reply_to=None):
    """
    reply_to: the remote device that asked (None = local microphone).
    The reply goes to that device, to all remote listeners, and to the
    local speakers as configured in REMOTE_LOCAL_PLAYBACK.
    """

    if not text:
        return

    voice = piper_voices.get(lang) or piper_voices[DEFAULT_LANGUAGE]

    remote_done = None

    try:

        print(f"\n[Speaking... ({lang})]")

        audio_buffer = io.BytesIO()

        with wave.open(audio_buffer, "wb") as wav_file:
            voice.synthesize_wav(text, wav_file)

        audio_buffer.seek(0)

        with wave.open(audio_buffer, "rb") as wav_file:

            sample_rate = wav_file.getframerate()
            channels = wav_file.getnchannels()
            sample_width = wav_file.getsampwidth()

            audio_data = wav_file.readframes(wav_file.getnframes())

        if sample_width != 2:
            raise RuntimeError(
                f"Unexpected Piper sample width: {sample_width}"
            )

        audio = (
            np.frombuffer(audio_data, dtype=np.int16).astype(np.float32)
            / 32768.0
        )

        # Piper voices are mono; downmix defensively if not.
        if channels > 1:
            audio = audio.reshape(-1, channels).mean(axis=1)

        audio = apply_robot_effect(audio, sample_rate)

        # ---- remote devices (streamed in the background) ----
        if remote_server is not None:

            targets = remote_server.output_targets(reply_to)

            if targets:
                remote_server.broadcast_state("speaking")
                remote_done = remote_server.send_audio(
                    audio, sample_rate, targets
                )
                print("[REMOTE] Sending reply to:", ", ".join(
                    remote_server.client_name(t) for t in targets
                ))

        # ---- local speakers ----
        if remote_server is None or REMOTE_LOCAL_PLAYBACK == "always" or (
            REMOTE_LOCAL_PLAYBACK == "local_input" and reply_to is None
        ):
            sd.play(audio.reshape(-1, 1), samplerate=sample_rate,
                    blocking=True)

        # Wait until the remote devices have played the reply too.
        if remote_done is not None:
            remote_done.result(timeout=len(audio) / sample_rate + 15)

        print("[Speech finished]")

    except Exception as error:

        print("[TTS error]", repr(error))

    finally:

        sd.stop()
        gc.collect()


# ============================================================
# LOAD WHISPER
# ============================================================

print("\nLoading faster-whisper...")

show_memory("Before Whisper loading")

whisper = WhisperModel(
    WHISPER_MODEL,
    device=WHISPER_DEVICE,
    compute_type=WHISPER_COMPUTE_TYPE,
    cpu_threads=4,
    num_workers=1
)

print("Whisper loaded.")

show_memory("After Whisper loading")


# ============================================================
# LOAD TEXT-TO-SPEECH VOICES
# ============================================================

print("\nLoading Piper TTS voices...")

piper_voices = {}

for _lang, _path in PIPER_MODELS.items():

    if not os.path.isfile(_path):
        print(f"[TTS] WARNING: voice file for '{_lang}' not found: {_path}")
        continue

    piper_voices[_lang] = PiperVoice.load(_path)
    print(f"[TTS] Voice loaded: {_lang} -> {os.path.basename(_path)}")

if DEFAULT_LANGUAGE not in piper_voices:
    print(f"Default voice '{DEFAULT_LANGUAGE}' could not be loaded. Exiting.")
    sys.exit(1)

if "de" not in piper_voices:
    print(
        "[TTS] German voice missing - German speech will be read "
        "with the default voice until it is downloaded."
    )

print("Piper TTS ready.")


# ============================================================
# CHECK OLLAMA
# ============================================================

print("\nChecking Ollama...")

try:

    ollama.list()

    print("Ollama connection OK.")
    print("Selected model:", OLLAMA_MODEL)

except Exception as error:

    print("Cannot connect to Ollama.")
    print(error)
    print("Make sure Ollama is running.")

    sys.exit(1)


# ============================================================
# CHECK CAMERA
# ============================================================

if camera_enabled:

    print("\nChecking webcam...")

    if cv2 is None:

        print(
            "[CAMERA] OpenCV is not installed (pip install opencv-python). "
            "Image analysis disabled."
        )
        camera_enabled = False

    elif capture_image() is None:

        print(
            "[CAMERA] WARNING: test picture failed. Image requests will "
            "get an error message. Try --list-cams and --cam N."
        )

    else:

        print("[CAMERA] Webcam OK.")


# ============================================================
# START REMOTE AUDIO SERVER
# ============================================================

if remote_enabled:

    print("\nStarting remote audio server...")

    try:

        from remote_audio import RemoteAudioServer, local_ip_addresses

        remote_server = RemoteAudioServer(
            host=REMOTE_HOST,
            port=remote_port,
            sample_rate=REMOTE_SAMPLE_RATE,
            token=REMOTE_TOKEN,
            max_recording_seconds=MAX_RECORDING_SECONDS,
            min_recording_seconds=MIN_SPEECH_DURATION,
            lead_seconds=REMOTE_AUDIO_LEAD_SECONDS,
        )

        remote_server.start()

    except Exception as error:

        print("[REMOTE] Cannot start the server:", error)
        print("Is 'websockets' installed (pip install -r requirements.txt)?")

        sys.exit(1)

    for _ip in local_ip_addresses() or ["<this computer's IP>"]:
        print(f"[REMOTE] Listening on ws://{_ip}:{remote_port}")


def set_remote_state(state):

    if remote_server is not None:
        remote_server.broadcast_state(state)


# ============================================================
# CONVERSATION HISTORY
# ============================================================

conversation = [
    {
        "role": "system",
        "content": SYSTEM_PROMPT
    }
]


def ask_ollama(text, lang=DEFAULT_LANGUAGE, image=None):
    """
    image: optional JPEG bytes from the webcam, sent with this question only.
    Pictures are NOT kept in the conversation history.
    """

    global conversation

    # History keeps clean text; a note marks turns that had a picture.
    history_text = text + " [camera picture attached]" if image else text

    conversation.append({
        "role": "user",
        "content": history_text
    })

    # The language hint is sent to the model only.
    language_name = LANGUAGE_NAMES.get(lang, "English")

    if image:
        llm_text = (
            f"{text}\n\n"
            f"(The attached picture was just taken live by your own camera. "
            f"Answer in {language_name}, in one or two short sentences, "
            f"based only on what you really see.)"
        )
    else:
        llm_text = f"{text}\n\n(Answer in {language_name}.)"

    user_message = {"role": "user", "content": llm_text}

    if image:
        user_message["images"] = [image]

    messages = conversation[:-1] + [user_message]

    start_time = time.time()

    try:

        show_memory("Before Ollama")

        print("[OLLAMA] Sending request" + (" with picture..." if image else "..."))

        response = ollama.chat(
            model=OLLAMA_MODEL,
            messages=messages,

            # IMPORTANT: Disable extended reasoning.
            think=False,

            options={
                "temperature": 0.3,

                # Kept small for fast voice interaction, but big enough
                # for a camera picture.
                "num_ctx": OLLAMA_NUM_CTX,

                # Prevent excessively long answers.
                "num_predict": 128
            },

            keep_alive="10m"
        )

        elapsed = time.time() - start_time

        message = response.message

        answer = (message.content or "").strip()

        thinking = getattr(message, "thinking", None)

        print("\n[OLLAMA DIAGNOSTICS]")
        print("Time:", round(elapsed, 2), "seconds")
        print("Answer length:", len(answer))
        print("Thinking length:", len(thinking or ""))

        prompt_tokens = getattr(response, "prompt_eval_count", None)
        generated_tokens = getattr(response, "eval_count", None)
        eval_duration = getattr(response, "eval_duration", None)

        if prompt_tokens:
            print("Prompt tokens:", prompt_tokens)

        if generated_tokens:
            print("Generated tokens:", generated_tokens)

        if generated_tokens and eval_duration:
            speed = generated_tokens / (eval_duration / 1e9)
            print("Generation speed:", round(speed, 2), "tokens/sec")

        if not answer:

            print("[OLLAMA WARNING] Empty answer received.")
            print(
                "[OLLAMA] Finish reason:",
                getattr(response, "done_reason", None)
            )

            conversation.pop()

            return None

        conversation.append({
            "role": "assistant",
            "content": answer
        })

        # Keep conversation history bounded.
        if len(conversation) > 11:
            conversation = [conversation[0]] + conversation[-10:]

        print("[OLLAMA] Response received.")

        show_memory("After Ollama")

        return answer

    except Exception as error:

        print("\n[OLLAMA ERROR]", repr(error))

        conversation.pop()

        return None


# ============================================================
# SPEECH RECOGNITION
# ============================================================

def transcribe(recording):
    """
    Returns (text, language) or None.
    The language is the one used for the reply and the TTS voice.
    """

    global current_language

    audio = None

    try:

        show_memory("Before transcription")

        # Convert microphone blocks to contiguous mono 1D audio.
        audio = np.concatenate(recording, axis=0).reshape(-1)

        audio = audio.astype(np.float32, copy=False)

        duration = len(audio) / SAMPLE_RATE

        print(
            f"[AUDIO] Shape: {audio.shape} | "
            f"Duration: {duration:.2f}s"
        )

        segments, info = whisper.transcribe(
            audio,
            language=LANGUAGE,
            beam_size=WHISPER_BEAM_SIZE,
            condition_on_previous_text=False,
            vad_filter=True,
            vad_parameters={
                "min_silence_duration_ms": 500
            }
        )

        # faster-whisper transcription is lazy.
        # Consume the generator completely.
        text_parts = []

        for segment in segments:

            segment_text = segment.text.strip()

            if segment_text:
                text_parts.append(segment_text)

        text = " ".join(text_parts).strip()

        show_memory("After transcription")

        if not text:
            print("[STT] No speech recognized.")
            return None

        # Language handling: ignore unsupported or low-confidence detections.
        detected = info.language
        confidence = info.language_probability

        if detected in piper_voices and confidence >= MIN_LANGUAGE_CONFIDENCE:
            current_language = detected
        else:
            print(
                f"[STT] Language '{detected}' ({confidence:.2f}) "
                f"not usable, keeping '{current_language}'"
            )

        print(
            f"\n[STT: {detected} {confidence:.2f} -> "
            f"using {current_language}] {text}"
        )

        return text, current_language

    finally:

        if audio is not None:
            del audio

        gc.collect()

        show_memory("After transcription cleanup")


# ============================================================
# PROCESS ONE RECORDED UTTERANCE (shared by both input modes)
# ============================================================

def process_recording(recording, reply_to=None):
    """
    Transcribe -> (webcam picture if asked) -> LLM -> speak.
    reply_to: remote device the recording came from (None = local mic).
    Clears buffers and the mic queue after.
    """

    if remote_server is not None:
        remote_server.busy.set()      # remote devices get "busy" now

    set_remote_state("processing")

    try:

        print("[Processing speech...]")

        show_memory("Starting speech processing")

        result = transcribe(recording)

        if result:

            text, lang = result

            image = None

            # The user asked the robot to look at something.
            if wants_camera(text):

                print("\n[Camera] Taking a picture...")

                image = capture_image()

                if image is None:

                    speak(
                        CAMERA_ERROR_MESSAGES.get(
                            lang, CAMERA_ERROR_MESSAGES["en"]
                        ),
                        lang,
                        reply_to
                    )

                    print("\n-----------------------------")

                    return

            print("\n[Ollama thinking...]")

            answer = ask_ollama(text, lang, image)

            if answer:

                print("\n[" + ROBOT_NAME + "]")
                print(answer)

                # Speak the response in the detected language.
                speak(answer, lang, reply_to)

                print("\n-----------------------------")

    except Exception as error:

        print("\nProcessing error:", error)

    finally:

        recording.clear()

        # Discard microphone audio captured while
        # processing and during playback.
        clear_audio_queue()

        if remote_server is not None:
            remote_server.busy.clear()

        set_remote_state("idle")

        gc.collect()

        show_memory("Ready for next recording")


def handle_remote_request(timeout=None):
    """
    Process one finished utterance from a remote device, if there is one.
    timeout=None: don't wait. Returns True if something was processed.
    """

    if remote_server is None:
        return False

    try:
        if timeout is None:
            audio, client = remote_server.recordings.get_nowait()
        else:
            audio, client = remote_server.recordings.get(timeout=timeout)
    except queue.Empty:
        return False

    print(f"\n[REMOTE] Speech from {remote_server.client_name(client)}")

    if REMOTE_SAMPLE_RATE != SAMPLE_RATE:
        from remote_audio import resample
        audio = resample(audio, REMOTE_SAMPLE_RATE, SAMPLE_RATE)

    process_recording([audio], reply_to=client)

    return True


# ============================================================
# MAIN LOOP: PUSH-TO-TALK
# ============================================================

def run_push_to_talk(minimum_blocks):

    recording = deque(maxlen=MAX_RECORDING_BLOCKS)
    pre_roll = deque(maxlen=PTT_PRE_ROLL_BLOCKS)

    active = False        # currently recording (key held)
    armed = True          # a new press only counts after the key was released
    tail_left = None      # blocks still to record after key release

    with sd.InputStream(
        device=args.mic,
        samplerate=SAMPLE_RATE,
        channels=CHANNELS,
        dtype="float32",
        blocksize=BLOCK_SIZE,
        callback=audio_callback
    ):

        print("Microphone ready. Hold SPACE to talk.\n")

        while True:

            # Short timeout so key press/release is noticed quickly
            # even between audio blocks.
            try:
                chunk = audio_queue.get(timeout=0.02)
            except queue.Empty:
                chunk = None

            down = is_ptt_down()

            # ------------------------------------------------
            # IDLE: waiting for the key
            # ------------------------------------------------

            if not active:

                drain_console_keys()

                # A remote device (ESP32-S3-BOX) sent an utterance.
                if handle_remote_request():
                    pre_roll.clear()
                    armed = not is_ptt_down()
                    print("\nHold SPACE to talk...")
                    continue

                if chunk is not None:
                    pre_roll.append(chunk)

                if not down:
                    armed = True

                elif armed:

                    active = True
                    tail_left = None

                    recording.clear()
                    recording.extend(pre_roll)

                    print("[Recording... release SPACE when done]")

                continue

            # ------------------------------------------------
            # RECORDING: key held (plus a short tail after release)
            # ------------------------------------------------

            if chunk is not None:
                recording.append(chunk)

            if down:
                tail_left = None
            elif tail_left is None:
                tail_left = PTT_RELEASE_TAIL_BLOCKS
            elif chunk is not None:
                tail_left -= 1

            duration = len(recording) * BLOCK_SIZE / SAMPLE_RATE

            released = tail_left is not None and tail_left <= 0
            max_duration_reached = duration >= MAX_RECORDING_SECONDS

            if not (released or max_duration_reached):
                continue

            # ------------------------------------------------
            # END RECORDING
            # ------------------------------------------------

            active = False
            armed = False      # holding past the limit must not re-trigger
            tail_left = None

            if max_duration_reached:
                print("[Maximum recording length reached]")

            if len(recording) >= minimum_blocks:
                process_recording(recording)
            else:
                print("[Too short - ignored. Hold SPACE while speaking.]")
                recording.clear()

            pre_roll.clear()
            clear_audio_queue()
            drain_console_keys()

            print("\nHold SPACE to talk...")


# ============================================================
# MAIN LOOP: AUTOMATIC VOICE ACTIVITY DETECTION (old behaviour)
# ============================================================

def run_vad(minimum_blocks):

    recording = deque(maxlen=MAX_RECORDING_BLOCKS)
    pre_roll = deque(maxlen=PRE_ROLL_BLOCKS)

    speaking = False
    silence_blocks = 0

    silence_limit = int(SILENCE_DURATION * SAMPLE_RATE / BLOCK_SIZE)

    with sd.InputStream(
        device=args.mic,
        samplerate=SAMPLE_RATE,
        channels=CHANNELS,
        dtype="float32",
        blocksize=BLOCK_SIZE,
        callback=audio_callback
    ):

        print("Microphone ready. Listening...\n")

        while True:

            # Timeout so remote requests are handled during silence too.
            try:
                chunk = audio_queue.get(timeout=0.05)
            except queue.Empty:
                chunk = None

            if not speaking and handle_remote_request():
                pre_roll.clear()
                print("\nListening again...")
                continue

            if chunk is None:
                continue

            audio_level = np.sqrt(np.mean(chunk ** 2))

            # ------------------------------------------------
            # WAITING FOR SPEECH
            # ------------------------------------------------

            if not speaking:

                pre_roll.append(chunk)

                if audio_level > SILENCE_THRESHOLD:

                    speaking = True

                    recording.clear()

                    # Include audio immediately before speech.
                    recording.extend(pre_roll)

                    silence_blocks = 0

                    print("[Listening...]")

            # ------------------------------------------------
            # RECORDING SPEECH
            # ------------------------------------------------

            else:

                # Append each new block exactly once.
                recording.append(chunk)

                if audio_level > SILENCE_THRESHOLD:
                    silence_blocks = 0
                else:
                    silence_blocks += 1

                duration = len(recording) * BLOCK_SIZE / SAMPLE_RATE

                silence_finished = silence_blocks >= silence_limit
                max_duration_reached = duration >= MAX_RECORDING_SECONDS

                # ------------------------------------------------
                # END RECORDING
                # ------------------------------------------------

                if silence_finished or max_duration_reached:

                    speaking = False

                    if len(recording) >= minimum_blocks:

                        process_recording(recording)
                        pre_roll.clear()

                    else:

                        recording.clear()

                    silence_blocks = 0

                    print("\nListening again...")


# ============================================================
# MAIN LOOP: REMOTE DEVICES ONLY (no local microphone)
# ============================================================

def run_remote_only():

    print("Waiting for remote devices...\n")

    while True:

        if handle_remote_request(timeout=0.5):
            print("\nWaiting for remote devices...")


# ============================================================
# ENTRY POINT FOR THE ASSISTANT
# ============================================================

def run_voice_assistant():

    print("\n===================================")
    print(" LOCAL VOICE ASSISTANT")
    print("===================================")

    print("Model:", OLLAMA_MODEL)
    print("STT:", WHISPER_MODEL)
    print("Device:", WHISPER_DEVICE)
    print("Voices:", ", ".join(piper_voices.keys()))
    if remote_only:
        print("Input mode: remote devices only")
    else:
        print("Input mode:", "push-to-talk (SPACE)" if push_to_talk
              else "automatic voice detection")
    print("Camera:", f"webcam {camera_index} (on request)" if camera_enabled
          else "disabled")
    print("Remote devices:", f"port {remote_port}, local playback: "
          f"{REMOTE_LOCAL_PLAYBACK}" if remote_server else "disabled")

    if remote_only:
        print("\nHold the button on the remote device while speaking.")
    elif push_to_talk:
        print("\nHold SPACE while speaking, release to send.")
    else:
        print("\nSpeak into your microphone.")

    if camera_enabled:
        print('Ask e.g. "What do you see?" to make the robot look.')

    print("Press CTRL+C to exit.\n")

    minimum_blocks = int(MIN_SPEECH_DURATION * SAMPLE_RATE / BLOCK_SIZE)

    if remote_only:
        run_remote_only()
    elif push_to_talk:
        run_push_to_talk(minimum_blocks)
    else:
        run_vad(minimum_blocks)


# ============================================================
# MAIN
# ============================================================

if __name__ == "__main__":

    try:

        run_voice_assistant()

    except KeyboardInterrupt:

        print("\n\nVoice assistant stopped.")

    except Exception as error:

        import traceback

        print("\nFatal error:", error)
        traceback.print_exc()

    finally:

        sd.stop()
