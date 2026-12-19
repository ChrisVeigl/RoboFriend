"""
Robot skill: the assistant drives its PathFollower base by voice.

    "go to the kitchen"     -> {"type": "skill", "target": "robot", "command": "go_to", "location": "kitchen"}
    "come back home"        -> ... "command": "go_home"
    "stop!"                 -> ... "command": "stop"
    "where are you?"        -> ... "command": "status"   (the answer goes back to the model)
    "you are in the hall, facing the kitchen"
                            -> ... "command": "set_position", "location": "hall", "facing": "kitchen"
                               (after somebody carried the robot; only while it stands)

Unlike the REST skills in skills.yaml this one is built in: the locations
come from the map exported by the navigation editor (robot_map.RobotMap),
the commands go through robot_link.RobotLink.

After a drive was started by voice, the robot reports by itself when it
arrives, when something blocks the way or when the drive fails. These
sentences are fixed texts (settings.ROBOT_MESSAGES), spoken through
Assistant.tick() - no language model request is needed for them.

In front of a closed door (on every drive, also one started in the Robot
tab) the robot opens the door itself if it has an opener, keeps it open
while it drives through, and otherwise asks somebody to open it, again and
again while the door stays closed. The opener runs in a thread of its own
(start_doors): a conversation must not delay it while the robot is in the door.
"""

import math
import queue
import threading
import time

from . import settings as S
from .remote_audio import EVERYWHERE
from .robot_map import RobotMap
from .skills import SkillResult

TARGET = "robot"
COMMANDS = ("go_to", "go_home", "stop", "status", "set_position")

# What the model is told when the robot refuses (the robot's own error names).
ERRORS = {
    "busy": "the driving base is busy",
    "run_cal_first": "the driving base is not calibrated yet",
    "tof_required": "the distance sensor of the driving base does not work",
    "unknown_location": "the driving base does not know this location (its map may be outdated)",
    "position_unconfirmed": "after a power problem you are not sure where you are, somebody has to confirm your "
                            "position in the Robot tab first",
    "floor_not_fitted": "your distance sensor cannot see the floor well enough yet, you do not drive until it can; "
                        "somebody may have to move you onto free floor",
    "position_unknown": "after a power problem you do not know where you are, somebody has to set your position "
                        "in the Robot tab first",
    "unknown_mark": "the driving base does not know this location (its map may be outdated)",
    "not_near_a_path": "you are not standing near one of your paths, somebody has to move you onto one",
    "no_route": "there is no path to this location",
    "route_too_long": "the way is too long",
    "no_map_and_no_trained_path": "the driving base has no map yet",
}

STATES = {
    "ALIGN": "turning on the spot", "OVERRIDE": "paused on the way",
    "MANUAL": "being driven by hand", "TEACH": "being taught a route",
    "SCAN": "looking at the walls around you", "CAL": "calibrating",
}


class RobotSkill:

    def __init__(self, link, floorplan_dir, moods=None):
        """
        link:  robot_link.RobotLink
        moods: moods in which the robot is willing to drive (None = always).
               Stopping and saying where it is work in every mood.
        """

        self.link = link
        self.map = RobotMap(floorplan_dir)
        self.moods = list(moods) if moods else None
        self.enabled = True

        self.drive = None                    # voice drive in progress: {"name", "lang", "reply_to", "waiting"}
        self.door = None                     # waiting at a closed door, see _door_event
        self.passing = None                  # driving through a door it opened, see _keep_open
        self.open_door = None                # callback(opener) -> True if the command was sent (Assistant)
        self._door_events = queue.Queue()
        self._door_lock = threading.Lock()
        self._closing = threading.Event()
        self.lang = S.DEFAULT_LANGUAGE       # language of the last conversation (Assistant)
        self._events = queue.Queue()         # robot events, from the server thread
        link.on_event = self._on_event

    def _on_event(self, data):
        self._events.put(data)
        self._door_events.put(data)

    # --------------------------------------------------------
    # For the language model
    # --------------------------------------------------------

    def locations(self):
        """Names the robot can be sent to (the homebase first, without plain junctions)."""

        if self.map.changed_on_disk():
            self.map.reload()

        return self.map.names(junctions=False)

    def allowed(self, mood):
        return self.moods is None or mood in self.moods

    def prompt(self, mood):

        names = self.locations()

        if not names:
            return ""

        lines = [
            "YOUR BODY: you stand on a driving base and can move through the rooms yourself.",
            'Send a "skill" action with target "robot":',
            '- go_to with "location": drive to one of these places: ' + ", ".join(names)
            + '. Example: {"type": "skill", "target": "robot", "command": "go_to", "location": "'
            + (names[1] if len(names) > 1 else names[0]) + '"}',
            '- go_home: drive back to your homebase ("home"), e.g. when asked to come back',
            "- stop: stop driving at once",
            "- status: find out where you are and what your driving base is doing; "
            "you get the result and can then answer",
            '- set_position with "location" and optionally "facing" (another place from the list): somebody '
            "tells you where you stand now, e.g. after carrying you there; \"facing\" is the place you look "
            'towards. Example for "you are in the hall, looking at the kitchen": {"type": "skill", "target": '
            '"robot", "command": "set_position", "location": "' + names[0] + '", "facing": "'
            + (names[1] if len(names) > 1 else names[0]) + '"}. Only when they say where you are, '
            "not when they ask you to go somewhere. Works only while you stand still.",
            "Use the location name exactly as listed; pick the one that fits what the user said "
            "(also in another language). If no place fits, say so and send no action.",
            "You only start the drive; you will say by yourself when you have arrived. "
            "So answer that you are on your way, not that you are already there.",
        ]

        if self.moods:
            ok = "allowed" if mood in self.moods else "NOT allowed right now"
            lines.append(f"Driving somewhere is only possible when your mood is {' or '.join(self.moods)} "
                         f"({ok}). Otherwise refuse and do not send go_to or go_home. "
                         "stop, status and set_position always work.")

        return "\n".join(lines)

    # --------------------------------------------------------
    # Execution
    # --------------------------------------------------------

    def execute(self, command, location=None, mood=None, lang="en", reply_to=None, facing=None):
        """Carry out one action of the model. Returns a skills.SkillResult."""

        def result(ok, detail, report=True):
            return SkillResult(TARGET, command or "", ok, detail, report)

        link = self.link

        if command == "stop":
            self.drive = None
            if not link.connected:
                return result(False, "your driving base is not connected, so you are not moving anyway")
            link.stop()
            return result(True, "stopped", False)

        if command == "status":
            return result(True, self.describe())

        if command == "set_position":
            return self._set_position(location, facing, result)

        if command == "go_home":
            location = "home"
        elif command != "go_to":
            return result(False, f"the driving base has no command '{command}'")

        if mood is not None and not self.allowed(mood):
            return result(False, f"not done: you refuse to drive while you are {mood}")

        if not link.responding:
            return result(False, "not done: your driving base is not connected")

        if not location:
            return result(False, "not done: the go_to action had no \"location\". "
                                 f"Known places: {', '.join(self.locations())}")

        node = self.map.node(location)
        if node is None:
            return result(False, f"not done: there is no place called '{location}'. "
                                 f"Known places: {', '.join(self.locations())}")
        name = node["name"]

        if link.status.get("pu"):                # a reset on the way, see PathFollower/README.md
            return result(False, "not done: " + ERRORS["position_unconfirmed" if link.status["pu"] == 1
                                                       else "position_unknown"])

        if link.state == "IDLE" and (link.location or "").lower() == name.lower():
            return result(True, f"not needed: you are already at {name}")

        # A drive in progress is stopped first: the robot only takes a new goal while it stands.
        if link.state not in ("IDLE", "MANUAL"):
            link.stop()
        deadline = time.monotonic() + 2.5
        while link.state != "IDLE" and time.monotonic() < deadline:
            time.sleep(0.05)
        if link.state != "IDLE":
            return result(False, "not done: " + ERRORS["busy"])

        self.drive = None
        self._drain()
        seq = link.last_event_seq()
        ok, err = link.goto(name)
        if not ok:
            return result(False, f"not done: the driving base did not answer ({err})")

        # The robot says in an event whether it found a way.
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            for _, data, _ in link.events_after(seq):
                if data is None:
                    continue
                if data.get("event") == "goto":
                    self.drive = {"name": name, "lang": lang, "reply_to": reply_to, "waiting": False}
                    return result(True, f"driving to {name}, {data.get('len_mm', 0) / 1000:.1f} m", False)
                if "error" in data:
                    err = str(data["error"])
                    return result(False, "not done: " + ERRORS.get(err, err.replace("_", " ")))
            time.sleep(0.05)

        if link.state in ("FOLLOW", "ALIGN"):
            self.drive = {"name": name, "lang": lang, "reply_to": reply_to, "waiting": False}
            return result(True, f"driving to {name}", False)

        return result(False, "not done: the driving base did not start")

    def _set_position(self, location, facing, result):
        """Somebody says where the robot stands (after carrying it): `at <location> [@heading]`."""

        link = self.link
        if not link.responding:
            return result(False, "not done: your driving base is not connected")
        known = ", ".join(self.locations())
        node = self.map.node(location) if location else None
        if node is None:
            return result(False, (f"not done: there is no place called '{location}'. " if location else
                                  "not done: the set_position action had no \"location\". ") + f"Known places: {known}")
        if link.state != "IDLE":
            return result(False, "not done: you are moving; you can only be told where you are while you stand still "
                                 "(say stop first)")

        heading = None
        if facing:
            other = self.map.node(facing)
            if other is None:
                return result(False, f"not done: there is no place called '{facing}' to face. Known places: {known}")
            dx, dy = other["x"] - node["x"], other["y"] - node["y"]
            if math.hypot(dx, dy) < 300:
                return result(False, f"not done: {other['name']} is where you stand, it gives no direction")
            heading = math.degrees(math.atan2(dy, dx))

        self.drive = None
        seq = link.last_event_seq()
        ok, err = link.at(node["name"], heading)
        if not ok:
            return result(False, f"not done: the driving base did not answer ({err})")
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            for _, data, _ in link.events_after(seq):
                if data is None:
                    continue
                if data.get("event") == "relocalized_manually":
                    how = {"given": f"facing {facing}", "location": "facing the way set for this place in the map",
                           "kept": "your heading is unchanged (if it is wrong, ask which place you face)"}.get(data.get("heading"), "")
                    return result(True, f"you now know you stand at {node['name']}" + (f", {how}" if how else ""))
                if "error" in data:
                    err = str(data["error"])
                    return result(False, "not done: " + ERRORS.get(err, err.replace("_", " ")))
            time.sleep(0.05)

        return result(False, "not done: the driving base did not confirm the position")

    def describe(self):
        """Where the robot is and what it does, as a sentence for the model."""

        link = self.link

        if not link.responding:
            return "your driving base is not connected, so you do not know where you are"

        status = link.status
        state = status.get("s")
        here = status.get("at")
        node, dist = self.map.nearest(status.get("x", 0), status.get("y", 0))

        if status.get("pu") == 2:
            place = "at an unknown place, because a power problem wiped your position"
        elif here:
            place = f"at {here}"
        elif node is not None and dist < 5000:
            place = f"{dist / 1000:.1f} m away from {node['name']}"
        else:
            place = "somewhere away from all known places"

        if state == "FOLLOW":
            left = max(0, len(link.route()) - int(status.get("idx", 0))) * 0.05
            text = f"you are driving to {status.get('tgt') or 'a location'}, {left:.1f} m left, now {place}"
            if status.get("blk"):
                text += "; right now you are waiting because " + \
                        ("a door is closed" if self.door else "something is in your way")
        elif state == "IDLE":
            text = f"you are standing {place}"
        else:
            text = f"you are {place}, {STATES.get(state, 'busy')}"
            if status.get("tgt"):
                text += f", on the way to {status['tgt']}"

        if status.get("pu") == 1:
            text += "; that is where you were before a power problem, somebody has to confirm it in the Robot tab"

        if not status.get("cal"):
            text += "; your driving base is not calibrated yet, so you cannot drive by yourself"
        elif not status.get("tof"):
            text += "; your distance sensor does not work, so you cannot drive by yourself"

        return text

    # --------------------------------------------------------
    # What the robot says by itself during a voice drive
    # --------------------------------------------------------

    def _drain(self):
        try:
            while True:
                self._events.get_nowait()
        except queue.Empty:
            pass

    def start_doors(self, open_door):
        """Operate the door openers from now on. open_door(opener) -> True if the command was sent."""

        self.open_door = open_door

        def run():
            while not self._closing.wait(0.1):
                try:
                    self.door_step()
                except Exception as error:  # noqa: BLE001
                    print("\n[ERROR] Door opener failed:", repr(error))

        threading.Thread(target=run, name="doors", daemon=True).start()

    def close(self):
        self._closing.set()

    def _door_info(self, number):
        """Door `number` of the robot's map, or None if the map here is another one."""

        if self.map.changed_on_disk():
            self.map.reload()
        doors = (self.map.nav or {}).get("doors", [])

        # The number only means something in the map that is on the robot.
        if isinstance(number, int) and 0 <= number < len(doors) and self.link.map_matches(self.map.nav_txt):
            return doors[number]

        return None

    def _door_side(self, info):
        """Distance (mm) of the robot from the door, positive on the side the door swings to; None if unknown."""

        pose = self.link.pose()
        if pose is None:
            return None
        (ax, ay), (nx, ny) = info["a"], info["n"]

        return (pose[0] - ax) * nx + (pose[1] - ay) * ny

    def _waiting(self):
        return self.link.state == "FOLLOW" and bool(self.link.status.get("blk"))

    def door_step(self):
        """Follows the robot's events at doors and operates the openers. Call often (any thread)."""

        if not self._door_lock.acquire(blocking=False):
            return
        try:
            while True:
                try:
                    self._door_event(self._door_events.get_nowait())
                except queue.Empty:
                    break
            if not self.link.connected:
                self.door = self.passing = None
            self._open_door()
            self._keep_open()
        finally:
            self._door_lock.release()

    def _door_event(self, data):
        """Keeps track of whether the robot waits in front of a closed door."""

        event = data.get("event")
        now = time.monotonic()

        if event == "waiting" and data.get("reason") == "door":
            self.door = {"door": data.get("door"), "asked": 0, "next": now + S.ROBOT_DOOR_HELP_AFTER_SECONDS,
                         "tof": data.get("tof_mm"), "tries": 0, "opened": False, "next_open": now}
            self.passing = None
        elif event == "resumed":
            door, self.door = self.door, None
            if door and door["opened"]:
                info = self._door_info(door["door"])
                side = self._door_side(info) if info else None
                if side is not None:
                    self.passing = {"info": info, "from_swing_side": side > 0, "until": now + 60,
                                    "next": door["sent"] + S.ROBOT_DOOR_KEEP_OPEN_SECONDS}
        elif event == "waiting":
            self.door = None                                         # something else (maybe in the doorway)
        elif event in ("goto", "arrived", "aborted", "override", "cliff"):
            self.door = self.passing = None

    def _open_door(self):
        """The robot waits at a door with an opener: open it, once more if it stays closed."""

        door = self.door
        now = time.monotonic()

        if door is None or self.open_door is None or door["tries"] >= S.ROBOT_DOOR_OPEN_TRIES \
                or now < door["next_open"] or not self._waiting():
            return

        info = self._door_info(door["door"])
        side = self._door_side(info) if info else None
        if side is None or not info["opener"]:
            door["tries"] = S.ROBOT_DOOR_OPEN_TRIES                  # nothing to operate: ask for help
            return

        # Never swing a door into the robot. The measured distance counts, the position may be off.
        room = math.dist(info["a"], info["b"]) + S.ROBOT_DOOR_SWING_ROOM_MM
        if side > 0 and not (isinstance(door["tof"], (int, float)) and door["tof"] >= room):
            print(f"[DOOR] Not opened: the robot is too near ({door['tof']} mm, the door needs {room:.0f} mm)")
            door["tries"] = S.ROBOT_DOOR_OPEN_TRIES
            return

        door["tries"] += 1
        if self.open_door(info["opener"]):
            door["opened"], door["sent"] = True, now
            door["next_open"] = door["next"] = time.monotonic() + S.ROBOT_DOOR_OPEN_WAIT_SECONDS
        else:
            door["tries"] = S.ROBOT_DOOR_OPEN_TRIES                  # not reachable: ask for help

    def _keep_open(self):
        """The robot drives through a door it opened: send "open" again until it is out of the door's way."""

        p = self.passing
        now = time.monotonic()

        if p is None:
            return

        side = self._door_side(p["info"])
        clear = 600.0                                                # its back is through the doorway ...
        if not p["from_swing_side"]:
            clear += math.dist(p["info"]["a"], p["info"]["b"])       # ... and out of the swing of the door
        gone = side is None or (-side if p["from_swing_side"] else side) > clear
        if gone or now > p["until"] or not S.ROBOT_DOOR_KEEP_OPEN_SECONDS:
            self.passing = None
        elif now >= p["next"]:
            p["next"] = now + S.ROBOT_DOOR_KEEP_OPEN_SECONDS
            self.open_door(p["info"]["opener"])

    def _door_text(self, number, lang):
        """The request to open door `number` of the robot's map."""

        key, values = "door", {}
        door = self._door_info(number)

        if door is not None:
            side = self._door_side(door)
            if door["name"]:
                key, values = "door_named", {"door": door["name"]}
            elif side is not None:
                room = door["rooms"][1 if side > 0 else 0]                  # the one behind the door
                room = " ".join(room.split("(")[0].replace("/", " ").split())       # as it is spoken
                if room:
                    key, values = "door_room", {"room": room}

        texts = S.ROBOT_MESSAGES.get(key) or S.ROBOT_MESSAGES.get("door") or {}
        text = texts.get(lang) or texts.get("en")

        return text.format(**values) if text else None

    def _ask_for_door(self):
        """[(text, lang, reply_to)]: the request to open the door, if it is time for it."""

        door = self.door

        if door is None:
            return []
        if door["asked"] >= S.ROBOT_DOOR_HELP_MAX or time.monotonic() < door["next"]:
            return []
        if not self._waiting():                                      # not (any more)
            return []
        if self.open_door is not None and door["tries"] < S.ROBOT_DOOR_OPEN_TRIES:
            return []                                                # the opener is tried first

        door["asked"] += 1
        door["next"] = time.monotonic() + S.ROBOT_DOOR_HELP_REPEAT_SECONDS
        lang = self.drive["lang"] if self.drive else self.lang
        text = self._door_text(door["door"], lang)

        return [(text, lang, EVERYWHERE)] if text else []      # somebody near the robot has to hear it

    def announcements(self):
        """
        Sentences to speak now: [(text, lang, reply_to)]. Call regularly
        (Assistant.tick). Only drives started by voice are announced, but
        help with a closed door is asked for on every drive.
        """

        out = []
        self.door_step()

        while True:
            try:
                data = self._events.get_nowait()
            except queue.Empty:
                break

            drive = self.drive
            if drive is None or not self.enabled:
                continue

            event = data.get("event")
            key = None

            if event == "arrived":
                key, self.drive = "arrived", None
            elif event == "aborted":
                reason = data.get("reason")
                self.drive = None
                if reason not in ("hub", "user", "reboot"):          # stopped on purpose: nothing to say
                    key = {"stalled": "stuck", "off_path": "lost",
                           "cannot_rejoin_too_far": "lost"}.get(reason, "failed")
            elif event == "waiting" and data.get("reason") != "door" and not drive["waiting"]:
                drive["waiting"] = True
                key = "blocked"
            elif event == "cliff":
                key = "edge"

            if key:
                texts = S.ROBOT_MESSAGES.get(key) or {}
                text = texts.get(drive["lang"]) or texts.get("en")
                if text:
                    out.append((text.format(name=drive["name"]), drive["lang"], drive["reply_to"]))

        if self.drive is not None and not self.link.connected:
            self.drive = None                                        # the robot is gone: nothing more to expect

        return out + self._ask_for_door()
