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

import os
import sys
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
from robofriend.remote_audio import RemoteAudioServer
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

    def act(command, location=None, lang="en"):
        action = {"type": "skill", "target": "robot", "command": command}
        if location:
            action["location"] = location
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
    check(schema["target"]["enum"] == ["robot"] and set(schema["command"]["enum"]) == {"go_to", "go_home", "stop", "status"}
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

    print("FAILED" if fails else "all tests passed")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
