"""
Robot skill: the assistant drives its PathFollower base by voice.

    "go to the kitchen"     -> {"type": "skill", "target": "robot", "command": "go_to", "location": "kitchen"}
    "come back home"        -> ... "command": "go_home"
    "stop!"                 -> ... "command": "stop"
    "where are you?"        -> ... "command": "status"   (the answer goes back to the model)

Unlike the REST skills in skills.yaml this one is built in: the locations
come from the map exported by the navigation editor (robot_map.RobotMap),
the commands go through robot_link.RobotLink.

After a drive was started by voice, the robot reports by itself when it
arrives, when something blocks the way or when the drive fails. These
sentences are fixed texts (settings.ROBOT_MESSAGES), spoken through
Assistant.tick() - no language model request is needed for them.
"""

import queue
import time

from . import settings as S
from .robot_map import RobotMap
from .skills import SkillResult

TARGET = "robot"
COMMANDS = ("go_to", "go_home", "stop", "status")

# What the model is told when the robot refuses (the robot's own error names).
ERRORS = {
    "busy": "the driving base is busy",
    "run_cal_first": "the driving base is not calibrated yet",
    "tof_required": "the distance sensor of the driving base does not work",
    "unknown_location": "the driving base does not know this location (its map may be outdated)",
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
        self._events = queue.Queue()         # robot events, from the server thread
        link.on_event = self._events.put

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
            "Use the location name exactly as listed; pick the one that fits what the user said "
            "(also in another language). If no place fits, say so and send no action.",
            "You only start the drive; you will say by yourself when you have arrived. "
            "So answer that you are on your way, not that you are already there.",
        ]

        if self.moods:
            ok = "allowed" if mood in self.moods else "NOT allowed right now"
            lines.append(f"Driving somewhere is only possible when your mood is {' or '.join(self.moods)} "
                         f"({ok}). Otherwise refuse and do not send go_to or go_home. "
                         "stop and status always work.")

        return "\n".join(lines)

    # --------------------------------------------------------
    # Execution
    # --------------------------------------------------------

    def execute(self, command, location=None, mood=None, lang="en", reply_to=None):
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

    def describe(self):
        """Where the robot is and what it does, as a sentence for the model."""

        link = self.link

        if not link.responding:
            return "your driving base is not connected, so you do not know where you are"

        status = link.status
        state = status.get("s")
        here = status.get("at")
        node, dist = self.map.nearest(status.get("x", 0), status.get("y", 0))

        if here:
            place = f"at {here}"
        elif node is not None and dist < 5000:
            place = f"{dist / 1000:.1f} m away from {node['name']}"
        else:
            place = "somewhere away from all known places"

        if state == "FOLLOW":
            left = max(0, len(link.route()) - int(status.get("idx", 0))) * 0.05
            text = f"you are driving to {status.get('tgt') or 'a location'}, {left:.1f} m left, now {place}"
            if status.get("blk"):
                text += "; right now you are waiting because something is in your way"
        elif state == "IDLE":
            text = f"you are standing {place}"
        else:
            text = f"you are {place}, {STATES.get(state, 'busy')}"
            if status.get("tgt"):
                text += f", on the way to {status['tgt']}"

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

    def announcements(self):
        """
        Sentences to speak now: [(text, lang, reply_to)]. Call regularly
        (Assistant.tick). Only drives started by voice are announced.
        """

        out = []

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
            elif event == "waiting" and not drive["waiting"]:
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

        return out
