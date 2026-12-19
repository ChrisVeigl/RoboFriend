"""
Test of driving by voice (robofriend/robot_skill.py) against the simulated
robot (robot_sim.py): what the language model is told, what its actions do,
and what the robot says by itself during a drive. No hardware, no speech
models, no Ollama and no window are needed:

    python robot_skill_test.py

The language model itself is not part of this test: its answers are given
as ready-made actions. The map exported by the navigation editor
(../PathFollower/floorplan/nav) must exist.
"""

import math
import os
import shutil
import sys
import tempfile
import time
import types

if "ollama" not in sys.modules:                  # the model is not asked here
    try:
        import ollama  # noqa: F401
    except ImportError:
        sys.modules["ollama"] = types.ModuleType("ollama")

from robofriend import settings as S
from robofriend.assistant import Assistant
from robofriend.llm import Brain
from robofriend.remote_audio import EVERYWHERE, RemoteAudioServer
from robofriend.robot_link import RobotLink
from robofriend.robot_skill import RobotSkill
from robot_link_test import SimThread, free_port, wait_for

HERE = os.path.dirname(os.path.abspath(__file__))
FLOORPLAN = os.path.join(HERE, "..", "PathFollower", "floorplan")

fails = 0


def check(ok, what):
    global fails
    print(("PASS  " if ok else "FAIL  ") + what)
    if not ok:
        fails += 1


class FakePersonality:
    name = "Robofriend"
    mood = "neutral"
    initial_mood = "neutral"

    def prompt(self):
        return "You are a robot."


class FakeMemory:
    def context(self, *args):
        return ""


NAV_DOORS = """NAV 3
MAPPOSE 0 0 0
NODE 0 0 0 0 home
NODE 1 4000 0 - lab
EDGE 0 0 1 2
V 0 0
V 4000 0
DOOR 2000 450 2000 -450 -1 0 1200 |IoT lab|Open office|Lounge / kitchen
DOOR 3000 450 3000 -450 -1 0 1200 opener1||Storage (core)|Lounge / kitchen
DOOR 3500 450 3500 -450 -1 0 1200
END
"""


def test_doors():
    """A closed door: the robot asks for help, on every drive, and again while the door stays closed."""

    folder = tempfile.mkdtemp(prefix="robot_skill_test_")
    os.makedirs(os.path.join(folder, "nav"))
    with open(os.path.join(folder, "nav", "nav.txt"), "w", encoding="utf-8", newline="\n") as f:
        f.write(NAV_DOORS)

    class Link:                                  # a robot standing in front of a door
        connected = responding = True
        state, location, target = "FOLLOW", None, "lab"
        status = {"s": "FOLLOW", "x": 800, "y": 0, "th": 0, "tgt": "lab", "blk": 1, "cal": 1, "tof": 1}
        same_map = True
        on_event = None
        def pose(self): return self.status["x"], self.status["y"], 0
        def map_matches(self, nav_txt): return self.same_map
        def route(self): return []

    link = Link()
    skill = RobotSkill(link, folder)
    after, repeat = S.ROBOT_DOOR_HELP_AFTER_SECONDS, S.ROBOT_DOOR_HELP_REPEAT_SECONDS
    S.ROBOT_DOOR_HELP_AFTER_SECONDS, S.ROBOT_DOOR_HELP_REPEAT_SECONDS = 0.2, 0.2
    opening = S.ROBOT_DOOR_OPEN_WAIT_SECONDS, S.ROBOT_DOOR_KEEP_OPEN_SECONDS
    M = S.ROBOT_MESSAGES

    def ask(door):
        link.on_event({"event": "waiting", "reason": "door", "door": door, "tof_mm": 1200})
        first = skill.announcements()
        time.sleep(0.25)
        return first, skill.announcements()

    try:
        first, then = ask(0)
        check(first == [] and then == [(M["door_named"]["en"].format(door="IoT lab"), "en", EVERYWHERE)],
              f"a closed door: after a moment the robot asks to open it, also without a voice drive: {then}")
        check("door is closed" in skill.describe(), "asked where it is, the robot says that a door is closed")
        check(skill.announcements() == [], "... not again at once")
        time.sleep(0.25)
        check(len(skill.announcements()) == 1, "... but again while the door stays closed")
        n = 2
        for _ in range(S.ROBOT_DOOR_HELP_MAX + 2):
            time.sleep(0.21)
            n += len(skill.announcements())
        check(n == S.ROBOT_DOOR_HELP_MAX, f"... {S.ROBOT_DOOR_HELP_MAX} times at most")

        skill.lang = "de"
        _, then = ask(1)
        check(then == [(M["door_room"]["de"].format(room="Lounge kitchen"), "de", EVERYWHERE)], f"a door without a name: the room behind it, in German: {then}")
        link.status = dict(link.status, x=3800)
        _, then = ask(1)
        check(then[0][0] == M["door_room"]["de"].format(room="Storage"), "... from the other side the other room")
        _, then = ask(2)
        check(then[0][0] == M["door"]["de"], "nothing known about the door: the door in front of me")
        before, link.status, link.state = link.status, dict(link.status, s="IDLE", pu=1, blk=0), "IDLE"
        r = skill.execute("go_to", "lab")
        check(not r.ok and "confirm" in r.detail and "confirm" in skill.describe(),
              "after a reset on the way the robot does not drive until its position is confirmed")
        link.status = dict(link.status, pu=2)
        check("unknown place" in skill.describe(), "... and says so when it lost its position")
        link.status, link.state = before, "FOLLOW"
        link.same_map = False
        _, then = ask(0)
        check(then[0][0] == M["door"]["de"], "another map on the robot: no wrong name")
        link.same_map = True

        skill.drive = {"name": "lab", "lang": "en", "reply_to": "box", "waiting": False}
        _, then = ask(0)
        check(then == [(M["door_named"]["en"].format(door="IoT lab"), "en", EVERYWHERE)], "on a voice drive: in the language of the request")
        audio = RemoteAudioServer(host="127.0.0.1", port=0, token=None)
        audio._clients = {r: {"role": r, "name": r} for r in ("ptt", "listener", "robot")}
        check(audio.output_targets(EVERYWHERE) == ["ptt", "listener"] and audio.output_targets(None) == ["listener"],
              "the request goes to all boxes and listeners, other sentences do not")

        link.on_event({"event": "waiting", "reason": "door", "door": 0})
        link.on_event({"event": "resumed"})
        skill.announcements()
        time.sleep(0.25)
        check(skill.announcements() == [], "the door opened before the robot asked: it says nothing")
        skill.drive = None
        link.on_event({"event": "waiting", "reason": "door", "door": 0})
        skill.announcements()
        link.status = dict(link.status, blk=0)
        time.sleep(0.25)
        check(skill.announcements() == [], "the robot is not waiting (an old event): it says nothing")

        # ---- doors with an opener ----
        S.ROBOT_DOOR_OPEN_WAIT_SECONDS, S.ROBOT_DOOR_KEEP_OPEN_SECONDS = 0.3, 0.3
        sent, works = [], [True]
        skill.open_door = lambda opener: (sent.append(opener), works[0])[1]
        skill.lang = "en"

        def robot(x, blk):
            link.status = dict(link.status, x=x, blk=blk)

        def wait_at(door, tof):
            sent.clear()
            link.on_event({"event": "waiting", "reason": "door", "door": door, "tof_mm": tof})

        robot(1700, 1)                                              # door 1 at x = 3000, swings to smaller x
        wait_at(1, 1200)
        texts = skill.announcements()
        check(sent == ["opener1"] and texts == [], "a door with an opener: the robot opens it and asks nobody")
        time.sleep(0.2)
        check(skill.announcements() == [] and len(sent) == 1, "... and gives it time to open")
        robot(1700, 0)
        link.on_event({"event": "resumed"})
        for x in range(1800, 3800, 100):                            # 2 m in about 2 s
            robot(x, 0)
            skill.door_step()
            time.sleep(0.1)
        check(4 <= len(sent) <= 8, f"... keeps it open while it drives through ({len(sent)} times)")
        n = len(sent)
        for _ in range(5):
            skill.door_step()
            time.sleep(0.1)
        check(len(sent) == n and skill.passing is None, "... and no longer when it is through")

        robot(1700, 1)
        wait_at(1, 1200)
        texts = []
        for _ in range(8):
            texts += skill.announcements()
            time.sleep(0.1)
        check(len(sent) == 2 and len(texts) >= 1 and texts[0][0] == M["door_room"]["en"].format(room="Lounge kitchen"),
              "the door stays closed: a second try, then the robot asks for help")

        robot(2600, 1)
        wait_at(1, 400)
        skill.announcements()
        time.sleep(0.25)
        check(len(skill.announcements()) == 1 and sent == [], "too near to a door that swings towards the robot: not opened, it asks for help")
        robot(3400, 1)
        wait_at(1, 350)
        skill.announcements()
        check(sent == ["opener1"], "... from the other side that does not matter")

        robot(1700, 1)
        works[0] = False
        wait_at(1, 1200)
        skill.announcements()
        time.sleep(0.25)
        check(len(skill.announcements()) == 1 and len(sent) == 1, "the opener does not answer: the robot asks for help")
        works[0] = True
        wait_at(0, 1200)
        skill.announcements()
        check(sent == [], "a door without an opener is not operated")
        link.same_map = False
        wait_at(1, 1200)
        skill.announcements()
        check(sent == [], "another map on the robot: no door is opened")
    finally:
        S.ROBOT_DOOR_HELP_AFTER_SECONDS, S.ROBOT_DOOR_HELP_REPEAT_SECONDS = after, repeat
        S.ROBOT_DOOR_OPEN_WAIT_SECONDS, S.ROBOT_DOOR_KEEP_OPEN_SECONDS = opening
        shutil.rmtree(folder, ignore_errors=True)


def main():

    if not os.path.exists(os.path.join(FLOORPLAN, "nav", "nav.txt")):
        print("No exported map in", FLOORPLAN)
        return 1

    port = free_port()
    server = RemoteAudioServer(host="127.0.0.1", port=port, token=None, accept_audio=False)
    link = RobotLink(server)
    server.start()

    personality = FakePersonality()
    brain = Brain(personality, FakeMemory(), None, "none", 4096, 0.5, 200, "5m", 10, 1000, S.LANGUAGE_NAMES)
    skill = RobotSkill(link, FLOORPLAN, ["neutral", "happy"])
    assistant = Assistant(brain, personality, FakeMemory(), None, tts=None, mute=True, robot=link,
                          robot_skill=skill)
    said = []                                    # what the assistant spoke or did
    assistant.events = lambda kind, data: said.append((kind, data)) if kind in ("robot", "action") else None

    def spoken():
        return [d["text"] for k, d in said if k == "robot"]

    def act(command, location=None, lang="en", facing=None):
        action = {"type": "skill", "target": "robot", "command": command}
        if location:
            action["location"] = location
        if facing:
            action["facing"] = facing
        return assistant._run_actions([action], None, False, lang, None)

    names = skill.locations()
    place = next(n for n in names if n != "home")
    far = names[-1]

    # ---- what the language model is told ----
    prompt = brain._system_prompt("go to the kitchen", None)
    schema = brain._schema()["properties"]["actions"]["items"]["properties"]
    check("YOUR BODY:" in prompt and all(n in prompt for n in names), "the prompt lists the places of the map")
    check(not any(n.lower().startswith("wp") and n[2:].isdigit() for n in names),
          "plain junctions (wp1, wp2, ...) are not offered as places")
    check(schema["target"]["enum"] == ["robot"] and set(schema["command"]["enum"]) == {"go_to", "go_home", "stop", "status", "set_position"}
          and schema["location"]["enum"] == names and "skill" in schema["type"]["enum"],
          "the answer format allows the robot commands and exactly these places")
    order = list(schema)
    check(order.index("target") < order.index("command") < order.index("location"),
          "... with the place after target and command (Ollama keeps this order)")
    personality.mood = "grumpy"
    check("NOT allowed right now" in brain._system_prompt("x", None), "the prompt says when driving is refused (mood)")
    personality.mood = "neutral"
    skill.enabled = False
    check("YOUR BODY:" not in brain._system_prompt("x", None) and "target" not in
          brain._schema()["properties"]["actions"]["items"]["properties"], "switched off, the model is told nothing about driving")
    skill.enabled = True

    # ---- without a robot ----
    results = act("go_to", place)
    check(len(results) == 1 and "not connected" in results[0], "without a robot the model is told that the base is not connected")
    check("not connected" in act("status")[0], "... also when asked where it is")

    # ---- with the simulated robot ----
    sim = SimThread(port, None, nav_dir=os.path.join(FLOORPLAN, "nav"), speed=6.0)
    check(wait_for(lambda: link.responding and link.location == "home"), "the simulated robot connects, standing on home")

    results = act("status")
    check(len(results) == 1 and "standing at home" in results[0], f"status: {results[0] if results else results}")

    results = act("go_to", "garage")
    check(results and "no place called 'garage'" in results[0] and link.state == "IDLE", "an unknown place is refused and the known ones are named")
    results = act("go_to")
    check(results and "no \"location\"" in results[0] and link.state == "IDLE", "go_to without a place: the model is told what is missing")

    personality.mood = "grumpy"
    results = act("go_to", place)
    check(results and "refuse to drive while you are grumpy" in results[0] and link.state == "IDLE", "a grumpy robot does not drive")
    check("standing" in act("status")[0], "... but still says where it is")
    personality.mood = "neutral"

    results = act("go_to", place.upper(), lang="de")
    check(results == [] and wait_for(lambda: link.state == "FOLLOW" and link.target == place),
          "go_to starts the drive (name in any case); the model's own reply stands")
    check(any(k == "action" and d["text"].startswith(f"robot go_to {place.upper()}: OK") for k, d in said), "the drive appears as an action in the window")
    results = act("status")
    check(results and f"driving to {place}" in results[0] and "m left" in results[0], f"status while driving: {results[0] if results else results}")
    assistant.tick()
    check(spoken() == [], "nothing is said while the robot is on its way")

    check(wait_for(lambda: link.state == "IDLE" and link.location == place, 90), "the robot arrives")
    wait_for(lambda: not skill._events.empty(), 2)
    assistant.tick()
    check(spoken() == [S.ROBOT_MESSAGES["arrived"]["de"].format(name=place)],
          f"the arrival is announced in the language of the request: {spoken()}")
    assistant.tick()
    check(len(spoken()) == 1 and skill.drive is None, "... once")

    results = act("go_to", place)
    check(results and "already at" in results[0], "asked to go where it stands, the model is told so")

    # ---- somebody carried the robot and says where it is ----
    node, other = skill.map.node(far), skill.map.node(place)
    results = act("set_position", far, facing=place)
    want = math.degrees(math.atan2(other["y"] - node["y"], other["x"] - node["x"]))
    check(results and "stand at" in results[0] and wait_for(lambda: link.location == far)
          and abs((link.status.get("th", 0) - want + 180) % 360 - 180) < 1,
          f"set_position puts the robot on the place, facing the other one: {results}")
    results = act("set_position", "garage")
    check(results and "no place called 'garage'" in results[0], "set_position on an unknown place is refused")
    results = act("set_position", far, facing="garage")
    check(results and "to face" in results[0], "... and an unknown place to face")
    check(schema["facing"]["enum"] == names, "the answer format offers the places to face")
    act("set_position", place)
    wait_for(lambda: link.location == place)

    # ---- a new goal while driving, stop ----
    said.clear()
    act("go_to", far)
    wait_for(lambda: link.state == "FOLLOW")
    time.sleep(0.5)
    results = act("go_home")
    check(results == [] and wait_for(lambda: link.state == "FOLLOW" and link.target == "home"),
          "a new goal while driving: the robot stops and drives to the new one (go_home)")
    results = act("stop")
    check(results == [] and wait_for(lambda: link.state == "IDLE"), "stop halts the robot")
    time.sleep(0.3)
    assistant.tick()
    check(spoken() == [] and skill.drive is None, "a drive that was stopped on purpose is not announced")
    results = act("status")
    check(results and "standing" in results[0] and "m away from" in results[0], f"status between two places: {results[0] if results else results}")

    personality.mood = "grumpy"
    act("go_to", place)
    personality.mood = "neutral"
    act("go_home")
    personality.mood = "grumpy"
    wait_for(lambda: link.state == "FOLLOW")
    check(act("stop") == [] and wait_for(lambda: link.state == "IDLE"), "stop works in every mood")
    personality.mood = "neutral"

    # ---- what the robot reports on the way ----
    said.clear()
    act("go_home")
    wait_for(lambda: link.state == "FOLLOW")
    skill._events.put({"event": "waiting", "reason": "obstacle"})
    skill._events.put({"event": "waiting", "reason": "obstacle"})
    assistant.tick()
    check(spoken() == [S.ROBOT_MESSAGES["blocked"]["en"]], "an obstacle on the way is announced once")
    skill._events.put({"event": "aborted", "reason": "stalled"})
    assistant.tick()
    check(spoken()[-1] == S.ROBOT_MESSAGES["stuck"]["en"].format(name="home") and skill.drive is None, "a failed drive is announced")
    link.stop()
    wait_for(lambda: link.state == "IDLE")
    skill._drain()

    # drives started in the Robot tab are not announced
    said.clear()
    link.goto(place)
    check(wait_for(lambda: link.state == "IDLE" and link.location == place, 90), "a drive started in the window ...")
    time.sleep(0.3)
    assistant.tick()
    check(spoken() == [], "... is not announced")

    # ---- the robot disappears during a voice drive ----
    act("go_home")
    wait_for(lambda: link.state == "FOLLOW")
    sim.stop()
    wait_for(lambda: not link.connected)
    assistant.tick()
    check(skill.drive is None and spoken() == [], "a robot that disconnects ends the drive quietly")

    test_doors()

    print("FAILED" if fails else "all tests passed")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
