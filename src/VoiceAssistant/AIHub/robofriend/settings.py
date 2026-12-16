"""
Technical settings of the Robofriend voice assistant.

The robot's character lives in config/personality.yaml, the skills (REST
calls, e.g. smart home) in config/skills.yaml. Paths below are absolute,
so the assistant can be started from any folder.
"""

import os
import re

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _path(*parts):
    return os.path.join(BASE_DIR, *parts)


# Addresses and credentials shared with the ESP32 firmwares. If the file
# exists, its SERVER_TOKEN and ROBOT_PI_HOST are used below.
SECRETS_FILE = os.path.normpath(_path("..", "common", "robofriend_secrets.h"))


def _read_secrets(path):
    """String #defines of a C header: {"NAME": "value"}; {} without the file."""
    defs = {}
    try:
        with open(path, encoding="utf-8") as f:
            for line in f:
                m = re.match(r'\s*#define\s+(\w+)\s+"([^"]*)"', line)
                if m:
                    defs[m.group(1)] = m.group(2)
    except OSError:
        pass
    return defs


SECRETS = _read_secrets(SECRETS_FILE)


# ============================================================
# FILES
# ============================================================

PERSONALITY_FILE = _path("config", "personality.yaml")
SKILLS_FILE = _path("config", "skills.yaml")

# Which smart home the skills in skills.yaml operate (skills marked with
# "smart_home: ..."): "openhab" = the real one of the lab (openHAB REST API),
# "sim" = the simulator in smart_home_sim. Command line: --smart-home sim
SMART_HOME = "openhab"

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

# Load the model at the start, with a short test question, so that the first
# real question is answered fast. This takes a few seconds, but one to three
# minutes after an update of Ollama or of the graphics driver (the GPU code is
# compiled again). After this time the program starts anyway. 0 = no warm-up.
OLLAMA_WARMUP_MAX_SECONDS = 300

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
LANGUAGE_SWITCH_CONFIDENCE = 0.98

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

# Optional shared secret that devices and the robot must send. Set it as
# SERVER_TOKEN in ../common/robofriend_secrets.h (the firmwares read it
# there too); the value here is used only without that file or define.
# Set one if other people use your network: without it, any device there
# can connect as a push-to-talk device or as the robot.
REMOTE_TOKEN = SECRETS.get("SERVER_TOKEN", "") or None

# Local speaker playback: "local_input" (only replies to the local
# microphone), "always" or "never".
REMOTE_LOCAL_PLAYBACK = "local_input"

REMOTE_AUDIO_LEAD_SECONDS = 0.4

# Pictures for the screens of the push-to-talk boxes: the BOOT button of
# the box switches between the robot eyes, the robot's live camera and the
# map around the robot (box_view.py). Pictures are only sent while a box
# shows the camera or the map, each after the box showed the last one.
BOX_VIEW_ENABLED = True
BOX_VIEW_CAMERA_FPS = 8           # at most this many camera pictures per second
BOX_VIEW_CAMERA_QUALITY = 60      # JPEG quality 1..95 (320x240 at 60: about 8 to 12 KB)
BOX_VIEW_MAP_FPS = 4              # map pictures: only when something changed, at most this often
BOX_VIEW_MAP_QUALITY = 75
BOX_VIEW_MAP_SPAN_M = 4.0         # metres of the map across the screen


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

# Log of the robot: events, memory and state once a second, restarts and
# their reason. One file per day (robofriend/robot_log.py).
ROBOT_LOG_DIR = _path("logs")

# The robot's settings changed in the Robot tab (Apply, speed slider) are
# kept here too. If the robot reports other values after it connects (its
# stored settings were lost), the hub sends them again and says so.
ROBOT_SETTINGS_FILE = _path("memory", "robot_settings.json")

# Driving by voice ("go to the kitchen", "come back home", "stop",
# "where are you?"). The places are the locations of the exported map.
ROBOT_SKILL_ENABLED = True

# Moods in which the robot is willing to drive somewhere (None = always).
# Stopping and saying where it is work in every mood.
ROBOT_SKILL_MOODS = ["neutral", "happy"]

# What the robot says by itself during a drive that was started by voice.
# {name} = the location. Remove an entry to keep the robot quiet about it.
# The door_... sentences are also spoken on drives started in the Robot tab:
# door_named: {door} = the name given to the door in the navigation editor,
# door_room: {room} = the room behind the door, door: neither is known.
ROBOT_MESSAGES = {
    "arrived": {"en": "I have arrived at {name}.",
                "de": "Ich bin bei {name} angekommen."},
    "blocked": {"en": "Something is in my way. I will wait until it is gone.",
                "de": "Da ist etwas im Weg. Ich warte, bis es frei ist."},
    "door_named": {"en": "Could somebody please help me? Please open the {door} door.",
                   "de": "Kann mir bitte jemand helfen? Bitte öffne die Tür: {door}."},
    "door_room":  {"en": "Could somebody please help me? Please open the door to the {room}.",
                   "de": "Kann mir bitte jemand helfen? Bitte öffne die Tür zu diesem Raum: {room}."},
    "door":       {"en": "Could somebody please help me? Please open the door in front of me.",
                   "de": "Kann mir bitte jemand helfen? Bitte öffne die Tür vor mir."},
    "edge":    {"en": "I stopped at an edge. Somebody has to steer me around it.",
                "de": "Ich bin an einer Kante stehen geblieben. Jemand muss mich darum herum lenken."},
    "stuck":   {"en": "I am stuck, my wheels do not turn. I did not get to {name}.",
                "de": "Ich stecke fest, meine Räder drehen sich nicht. Ich bin nicht bei {name} angekommen."},
    "lost":    {"en": "I lost my way to {name} and stopped.",
                "de": "Ich habe den Weg zu {name} verloren und bin stehen geblieben."},
    "failed":  {"en": "I had to stop. I did not get to {name}.",
                "de": "Ich musste anhalten. Ich bin nicht bei {name} angekommen."},
}

# Doors with an opener (navigation editor, right-click the door: the name
# of a device in config/skills.yaml with a command "open"). The robot opens
# them itself when it waits in front of them.
#   WAIT:      seconds the door gets to open, then it is tried once more,
#              then the robot asks for help
#   TRIES:     how often it is tried
#   KEEP_OPEN: while the robot drives through, "open" is sent again every
#              ... seconds, so that the door does not close on it
#              (0 = send it only once)
#   SWING_ROOM: a door that swings towards the robot is only opened if the
#              robot is this much farther away (mm) than the door is wide
ROBOT_DOOR_OPEN_WAIT_SECONDS = 8
ROBOT_DOOR_OPEN_TRIES = 2
ROBOT_DOOR_KEEP_OPEN_SECONDS = 4
ROBOT_DOOR_SWING_ROOM_MM = 100

# In front of a closed door: ask for help after this many seconds, again
# every ... seconds while the door stays closed, at most ... times.
ROBOT_DOOR_HELP_AFTER_SECONDS = 2
ROBOT_DOOR_HELP_REPEAT_SECONDS = 20
ROBOT_DOOR_HELP_MAX = 5


# ============================================================
# ROBOT (Raspberry Pi: face, ears, sounds, camera)
# ============================================================

# The real robot's Raspberry Pi (src/Pi/robofriend.py): its web server
# shows the mood on the robot's face and ears, plays sounds and tilts the
# camera; mjpg-streamer sends the live camera picture. While the Pi
# answers, the window has a "Live view" tab and pictures for questions
# are taken with the robot's camera instead of the webcam.
# --no-robot-pi switches it off, --pi-host sets another address (also in
# the window: Camera and skills -> Robot address).
ROBOT_PI_ENABLED = True
# IP address or host name of the Pi: ROBOT_PI_HOST in
# ../common/robofriend_secrets.h, else the value here.
ROBOT_PI_HOST = SECRETS.get("ROBOT_PI_HOST") or "192.168.1.137"
ROBOT_PI_API_PORT = 8765          # Flask (webserverModule.py)
ROBOT_PI_STREAM_PORT = 8080       # mjpg-streamer (start_robofriend.sh)

# True = camera pictures for questions come from the robot while it is
# online (the webcam is used when it is not).
ROBOT_PI_CAMERA = True

# Face (eyes x, eyes y: -100..100, mouth -100 sad .. 100 happy) and ear
# colour (r, g, b: 0..255) for each mood.
ROBOT_PI_MOODS = {
    "grumpy":  {"face": (-46, -40, -10), "ears": (255, 0, 0)},      # red
    "neutral": {"face": (0, 0, 20),      "ears": (0, 255, 255)},    # cyan
    "happy":   {"face": (9, -47, 80),    "ears": (255, 110, 0)},    # orange
}

# Sounds played on the robot (paths below src/Pi/data; one is picked at
# random). Empty list = no sound.
#   obstacle: the PathFollower stops in front of an obstacle (not at a
#             closed door: there it asks for help, see ROBOT_MESSAGES)
#   happy:    a kind message while the robot is happy (giggle)
#   grumpy:   a rude message while the robot is grumpy
ROBOT_PI_SOUNDS = {
    "obstacle": ["random/horn.wav"],
    "happy":    ["mood/happy.wav"],
    "grumpy":   ["random/burp.wav", "random/fart.wav"],
}

# At most one obstacle horn in this many seconds.
ROBOT_PI_OBSTACLE_SOUND_SECONDS = 8

# "look up" / "look down": servo steps per command (range 10..150, + = up).
ROBOT_PI_TILT_STEP = 30

# Phrases that tilt the camera (regular expressions on the lower-case text
# without punctuation). "look up the weather" is not a tilt.
ROBOT_LOOK_UP_PATTERNS = [
    r"\blook(ing)? up(wards?)?\b(?! (the|a|an|what|how|who|where|when|why|which|this|that|it|some|for|on|in|to|information)\b)",
    r"\b(tilt|turn|move|raise|lift) (your |the )?(camera|head|eyes?) up(wards?)?\b",
    r"\b(raise|lift) (your |the )?(camera|head|eyes?)\b",
    r"\b(schau|schaue|guck|gucke|sieh|blick|blicke)( mal| bitte)* (nach )?(oben|hoch|rauf)\b",
    r"\b(kamera|kopf|blick)( mal| bitte)* (nach )?(oben|hoch)\b",
]
ROBOT_LOOK_DOWN_PATTERNS = [
    r"\blook(ing)? down(wards?)?\b(?! (on|upon) )",
    r"\b(tilt|turn|move|lower) (your |the )?(camera|head|eyes?) down(wards?)?\b",
    r"\blower (your |the )?(camera|head|eyes?)\b",
    r"\b(schau|schaue|guck|gucke|sieh|blick|blicke)( mal| bitte)* (nach )?(unten|runter|herunter)\b",
    r"\b(kamera|kopf|blick)( mal| bitte)* (nach )?(unten|runter)\b",
]
