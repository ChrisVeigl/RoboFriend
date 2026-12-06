"""
Technical settings of the Robofriend voice assistant.

The robot's character lives in config/personality.yaml, the skills (REST
calls, e.g. smart home) in config/skills.yaml. Paths below are absolute,
so the assistant can be started from any folder.
"""

import os

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _path(*parts):
    return os.path.join(BASE_DIR, *parts)


# ============================================================
# FILES
# ============================================================

PERSONALITY_FILE = _path("config", "personality.yaml")
SKILLS_FILE = _path("config", "skills.yaml")

# Long-term memory (persons, places, notes, photos). Created on first use.
MEMORY_DIR = _path("memory")


# ============================================================
# USER INTERFACE
# ============================================================

# True = window with settings, conversation, memory and log (default).
# False = console only (same as --no-gui).
GUI_ENABLED = True


# ============================================================
# LANGUAGE MODEL (Ollama)
# ============================================================

OLLAMA_MODEL = "qwen3.5:4b"

# Context window for every request. 8192 leaves room for the personality,
# memory, skills, conversation history and camera pictures. Keep it
# constant: changing num_ctx between requests makes Ollama reload the model.
OLLAMA_NUM_CTX = 8192

OLLAMA_TEMPERATURE = 0.4

# Upper limit for one answer in tokens (the JSON answer includes actions).
OLLAMA_MAX_TOKENS = 400

OLLAMA_KEEP_ALIVE = "10m"

# Conversation history sent with each request (user + robot messages).
HISTORY_MAX_MESSAGES = 12

# After this pause a new conversation starts: the conversation with a known
# person is summarized into memory, history is cleared, the mood is reset.
CONVERSATION_TIMEOUT_SECONDS = 300


# ============================================================
# MEMORY
# ============================================================

# Size limit for the memory section in the prompt (characters).
MEMORY_CONTEXT_MAX_CHARS = 2500

# When the user asks "who is this?" with a camera picture, up to this many
# reference photos of known persons are sent along (0 = off).
MEMORY_MAX_REFERENCE_PHOTOS = 3

# Phrases that make the robot compare the camera picture with known persons.
RECOGNITION_TRIGGERS = [
    "who is this", "who is that", "who am i", "do you know me",
    "do you recognize", "do you remember me", "who do you see",
    "wer ist das", "wer bin ich", "kennst du mich", "erkennst du",
    "weißt du wer", "wen siehst du",
]


# ============================================================
# SPEECH RECOGNITION (faster-whisper)
# ============================================================

# Local model folder (see Readme) or a model name such as "small".
WHISPER_MODEL = _path("whisper-small")

WHISPER_DEVICE = "cuda"
WHISPER_COMPUTE_TYPE = "float16"
WHISPER_BEAM_SIZE = 3

# None = auto-detect the spoken language on every utterance.
LANGUAGE = None

# Below this Whisper confidence the previous language is kept.
MIN_LANGUAGE_CONFIDENCE = 0.6

# Switching to another language (e.g. English -> German) is made harder
# than staying: the new language must have at least this share of the
# probability among the supported languages (0.5 = switch easily,
# 0.95 = hardly ever) ...
LANGUAGE_SWITCH_CONFIDENCE = 0.85

# ... and the utterance must be at least this long. Whisper often guesses
# the language wrong for short phrases like "yes", "OK" or a name.
LANGUAGE_SWITCH_MIN_SECONDS = 1.5

DEFAULT_LANGUAGE = "en"

LANGUAGE_NAMES = {
    "en": "English",
    "de": "German",
}


# ============================================================
# MICROPHONE
# ============================================================

SAMPLE_RATE = 16000
CHANNELS = 1
BLOCK_SIZE = 1600                 # 100 ms

MIN_SPEECH_DURATION = 0.4
MAX_RECORDING_SECONDS = 30
AUDIO_QUEUE_BLOCKS = 20

# ---- Push-to-talk (default) ----
# True  = hold SPACE to talk
# False = automatic voice activity detection (same as --vad)
PUSH_TO_TALK = True

PTT_VK = 0x20                     # Windows virtual-key code for SPACE
PTT_PRE_ROLL_BLOCKS = 2           # kept from before the key press
PTT_RELEASE_TAIL_BLOCKS = 2       # recorded after the key release

# Only count SPACE while the console window has focus. Leave False with
# Windows Terminal, where the focus check can fail.
PTT_REQUIRE_CONSOLE_FOCUS = False

# ---- Voice activity detection (--vad) ----
SILENCE_THRESHOLD = 0.012
SILENCE_DURATION = 0.8
PRE_ROLL_BLOCKS = 5


# ============================================================
# WEBCAM
# ============================================================

CAMERA_ENABLED = True             # --no-camera switches it off
CAMERA_INDEX = 0                  # --cam N, list with --list-cams
CAMERA_WARMUP_FRAMES = 15
CAMERA_MAX_SIZE = 768             # longest image side in pixels
CAMERA_JPEG_QUALITY = 90

# Last picture sent to the model (None = never write to disk).
CAMERA_SAVE_SNAPSHOT = _path("last_snapshot.jpg")

# A picture is taken if the question contains one of these phrases
# (whole words, case-insensitive, punctuation ignored).
CAMERA_TRIGGERS = [
    # English
    "what do you see", "what can you see", "what are you seeing",
    "can you see", "do you see", "read this", "read that",
    "look at", "look around", "take a look", "have a look",
    "take a picture", "take a photo", "take a snapshot",
    "use your camera", "use the camera", "through your camera",
    "camera", "webcam", "in front of you",
    "describe the scene", "describe this scene", "describe what you see",
    "what am i holding", "what is this", "what's this", "what is that", "what's that",
    "what are these", "what are those", "what color", "what colour",
    "how many fingers", "how do i look", "what am i wearing",
    # German
    "was siehst du", "was kannst du sehen", "siehst du", "kannst du sehen",
    "schau", "schaue", "guck", "sieh mal", "sieh dir", "sieh dich um",
    "mach ein foto", "mach ein bild", "kamera", "webcam", "vor dir",
    "beschreibe die szene", "beschreib die szene", "beschreibe was du siehst",
    "beschreib was du siehst", "lies das", "lese das vor", "lies das hier",
    "was halte ich", "was ist das", "was ist das hier", "was ist dort", "was sind das",
    "welche farbe", "wie viele finger", "wie sehe ich aus", "was habe ich an",
]

# Patterns (regular expressions) for the many ways to ask the same thing,
# checked on the lower-case text without punctuation, e.g.
# "describe what you see", "what's that over there", "was ist denn das".
CAMERA_TRIGGER_PATTERNS = [
    r"\bwhat( is|'s| are)( this| that| these| those| here| there)\b",
    r"\bdescribe (what|the|this|that|these|those|my|your|everything|it)\b",
    r"\bwhat (do|can|did) you (see|notice|recognize|recognise|spot)\b",
    r"\b(can|could) you (see|read|recognize|recognise|identify)\b",
    r"\b(look|looking) (at|here|around)\b",
    r"\bwas (ist|sind) (denn )?(das|dies|hier|dort|da)\b",
    r"\bbeschreib(e)? (mal )?(was|die|das|den|dies|mich|alles)\b",
    r"\bwas (siehst|erkennst|bemerkst) du\b",
    r"\b(siehst|erkennst) du\b",
]

# These phrases take a picture that is stored in memory with the entry
# ("remember me" -> photo of the person, used later to recognize them).
# Plain "remember that ..." is not in the list: no picture for facts.
CAMERA_MEMORY_TRIGGERS = [
    "remember me", "remember my face", "remember this person",
    "remember this place", "remember this object", "remember this thing",
    "remember what you see", "remember how",
    "save a picture", "save a photo",
    "merk dir mich", "merk dir mein gesicht", "merk dir diese person",
    "merk dir diesen ort", "merk dir dieses ding", "merk dir diesen gegenstand",
    "merk dir was du siehst", "merk dir wie",
    "merke dir mich", "merke dir mein gesicht", "merke dir diesen ort",
    # more photos for an entry that already exists
    "add a photo", "add a picture", "add another photo", "add another picture",
    "another photo", "another picture", "take another photo", "take another picture",
    "one more photo", "one more picture",
    "noch ein foto", "noch ein bild", "ein weiteres foto", "ein weiteres bild",
    "füge ein foto hinzu", "füg ein foto hinzu", "füge ein bild hinzu",
]

# Spoken when a picture was requested but the camera failed.
CAMERA_ERROR_MESSAGES = {
    "en": "I would love to look, but my camera is not working. Typical.",
    "de": "Ich würde ja gerne schauen, aber meine Kamera funktioniert nicht. Typisch.",
}


# ============================================================
# TEXT-TO-SPEECH (Piper) AND ROBOT VOICE
# ============================================================

VOICE_DIR = _path("voices")

PIPER_MODELS = {
    "en": os.path.join(VOICE_DIR, "en_US-lessac-medium.onnx"),
    "de": os.path.join(VOICE_DIR, "de_DE-eva_k-x_low.onnx"),
}

# "subtle" (default, natural), "robot" (tin can + jet flanger), "phaser"
# (sweeping android), "dalek" (heavy metal hall). Listen to all of them:
#   python -m robofriend.audio_effects "Hello, I am Robofriend."
ROBOT_PRESET = "subtle"

REVERB_TAIL_SECONDS = 0.35


# ============================================================
# REMOTE AUDIO DEVICES (ESP32-S3-BOX / ESP-VoCat push-to-talk, listeners)
# ============================================================

REMOTE_ENABLED = False            # --remote switches it on
REMOTE_HOST = "0.0.0.0"
REMOTE_PORT = 8765                # --remote-port N

# 16 bit mono PCM in both directions; must match the ESP32 firmware.
REMOTE_SAMPLE_RATE = 16000

# Optional shared secret (SERVER_TOKEN in ../common/robofriend_secrets.h).
# Set one if other people use your network: without it, any device there
# can connect as a push-to-talk device or as the robot.
REMOTE_TOKEN = None

# Local speaker playback: "local_input" (only replies to the local
# microphone), "always" or "never".
REMOTE_LOCAL_PLAYBACK = "local_input"

REMOTE_AUDIO_LEAD_SECONDS = 0.4


# ============================================================
# ROBOT (PathFollower)
# ============================================================

# True = the robot may connect (same port and token as the remote audio
# devices, also without --remote). --no-robot switches it off. Then the
# port is only opened with --remote.
ROBOT_ENABLED = True

# Floor plan and navigation project of the robot (made with
# PathFollower/floorplan/generate_map.py and nav_editor.py).
ROBOT_FLOORPLAN_DIR = os.path.normpath(_path("..", "PathFollower", "floorplan"))

# Driving by voice ("go to the kitchen", "come back home", "stop",
# "where are you?"). The places are the locations of the exported map.
ROBOT_SKILL_ENABLED = True

# Moods in which the robot is willing to drive somewhere (None = always).
# Stopping and saying where it is work in every mood.
ROBOT_SKILL_MOODS = ["neutral", "happy"]

# What the robot says by itself during a drive that was started by voice.
# {name} = the location. Remove an entry to keep the robot quiet about it.
ROBOT_MESSAGES = {
    "arrived": {"en": "I have arrived at {name}.",
                "de": "Ich bin bei {name} angekommen."},
    "blocked": {"en": "Something is in my way. I will wait until it is gone.",
                "de": "Da ist etwas im Weg. Ich warte, bis es frei ist."},
    "edge":    {"en": "I stopped at an edge. Somebody has to steer me around it.",
                "de": "Ich bin an einer Kante stehen geblieben. Jemand muss mich darum herum lenken."},
    "stuck":   {"en": "I am stuck, my wheels do not turn. I did not get to {name}.",
                "de": "Ich stecke fest, meine Räder drehen sich nicht. Ich bin nicht bei {name} angekommen."},
    "lost":    {"en": "I lost my way to {name} and stopped.",
                "de": "Ich habe den Weg zu {name} verloren und bin stehen geblieben."},
    "failed":  {"en": "I had to stop. I did not get to {name}.",
                "de": "Ich musste anhalten. Ich bin nicht bei {name} angekommen."},
}
