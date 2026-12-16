"""
Test of the robot link (robofriend/robot_link.py and the "robot" role of
remote_audio.py) against the simulated robot (robot_sim.py). No hardware,
no speech models and no window are needed:

    python robot_link_test.py

It uses the map exported by the navigation editor
(../PathFollower/floorplan/nav) if there is one, otherwise a small
built-in map.
"""

import asyncio
import json
import math
import os
import socket
import sys
import tempfile
import threading
import time
import zlib

from robofriend.remote_audio import RemoteAudioServer
from robofriend.robot_link import RobotLink
from robot_sim import SimRobot, parse_nav, route_points

HERE = os.path.dirname(os.path.abspath(__file__))
NAV_DIR = os.path.join(HERE, "..", "PathFollower", "floorplan", "nav")

SMALL_NAV = b"""NAV 1
MAPPOSE 2000 3000 90
NODE 0 0 0 0 home
NODE 1 1000 0 - Living room
NODE 2 1000 1000 45.0 Kitchen
EDGE 0 0 1 2
V 0 0
V 1000 0
EDGE 1 1 2 2
V 1000 0
V 1000 1000
END
"""

fails = 0


def check(ok, what):
    global fails
    print(("PASS  " if ok else "FAIL  ") + what)
    if not ok:
        fails += 1


def wait_for(condition, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.02)
    return condition()


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class SimThread:
    """Runs a simulated robot in its own thread until stop()."""

    def __init__(self, port, token, **kw):
        self.robot = SimRobot("sim", token, **kw)
        self.url = f"ws://127.0.0.1:{port}"
        self.loop = None
        self.task = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        async def main():
            self.loop = asyncio.get_running_loop()
            self.task = asyncio.current_task()
            try:
                await self.robot.run(self.url)
            except asyncio.CancelledError:
                pass
            except Exception as error:  # noqa: BLE001
                self.error = error
        asyncio.run(main())

    def stop(self):
        if self.loop is not None and self.task is not None:
            self.loop.call_soon_threadsafe(self.task.cancel)
        self.thread.join(3)


async def raw_hello(port, hello):
    """Connect, send one hello, return the first answer."""

    from websockets.asyncio.client import connect

    async with connect(f"ws://127.0.0.1:{port}") as ws:
        await ws.send(json.dumps(hello))
        try:
            return json.loads(await asyncio.wait_for(ws.recv(), 3))
        except Exception:  # noqa: BLE001
            return {}


def main():

    port = free_port()
    server = RemoteAudioServer(host="127.0.0.1", port=port, token="secret", accept_audio=False)
    server.start()

    # ---- who may connect ----
    answer = asyncio.run(raw_hello(port, {"type": "hello", "role": "robot", "name": "x", "token": "secret"}))
    check(answer.get("type") == "error", "a robot is refused while robot support is off")

    kept = os.path.join(tempfile.mkdtemp(prefix="robot_link_test_"), "robot_settings.json")
    link = RobotLink(server, settings_file=kept)
    events = []
    link.on_event = events.append

    answer = asyncio.run(raw_hello(port, {"type": "hello", "role": "robot", "name": "x", "token": "wrong"}))
    check(answer.get("type") == "error" and "token" in answer.get("message", ""), "a wrong token is refused")
    answer = asyncio.run(raw_hello(port, {"type": "hello", "role": "ptt", "name": "box", "token": "secret"}))
    check(answer.get("type") == "error" and "--remote" in answer.get("message", ""),
          "audio devices are refused when the server was started for the robot only")
    check(wait_for(lambda: not link.connected, 1), "refused connections do not count as a robot")

    check(link.command("list", wait=0.5) == (False, "robot not connected") and not link.stop(),
          "commands report that no robot is connected")

    # ---- connect ----
    sim = SimThread(port, "secret", speed=8.0)
    check(wait_for(lambda: link.responding), "the simulated robot connects and reports its status")
    snap = link.snapshot()
    check(snap["name"] == "sim" and snap["firmware"] == "0.8.4-sim" and snap["limits"]["nodes"] == 32
          and snap["limits"]["edges"] == 50 and snap["limits"]["guides"] == 64, "name, firmware version and limits are known")
    check(wait_for(lambda: link.settings.get("vCruise", {}).get("v") == 100), "settings arrive after the connection")
    check(wait_for(lambda: any(d and d.get("link") == "up" for _, d, _ in link.events_after(0))),
          "events of the robot are collected")
    check(link.pose() == (0, 0, 0.0) and link.status["s"] == "IDLE" and not link.status["nav"]["ok"],
          "pose and state are reported; the robot has no map yet")
    check(("pathfollower-sim", "robot") in server.clients() or ("sim", "robot") in server.clients(),
          "the robot is listed among the connected devices")

    # ---- map upload ----
    if os.path.exists(os.path.join(NAV_DIR, "nav.txt")):
        with open(os.path.join(NAV_DIR, "nav.txt"), "rb") as f:
            nav_txt = f.read()
        with open(os.path.join(NAV_DIR, "grid.bin"), "rb") as f:
            grid = f.read()
        print(f"      (using the exported map: {len(nav_txt)} + {len(grid)} bytes)")
    else:
        nav_txt, grid = SMALL_NAV, None
        print("      (no exported map found: using the built-in one)")

    nav = parse_nav(nav_txt.decode())
    goal = 1
    goal_name = nav["nodes"][goal]["name"]

    check(not link.map_matches(nav_txt), "the hub sees that the robot's map differs")
    ok, message = link.upload({"nav.txt": nav_txt[:-5]})
    check(not ok and "refused" in message, f"a cut-off map is refused ({message})")
    ok, message = link.upload({"settings.bin": b"x"})
    check(not ok, "only the navigation files can be uploaded")
    ok, message = link.upload({"nav.txt": b"x" * 40000})
    check(not ok and "too large" in message, "a file above the robot's limit is not even sent")

    files = {"nav.txt": nav_txt}
    if grid:
        files["grid.bin"] = grid
    ok, message = link.upload(files)
    check(ok, f"the map is uploaded ({message})")
    check(wait_for(lambda: link.map_matches(nav_txt)), "the robot reports the new map (CRC matches)")
    st = link.status["nav"]
    check(st["nodes"] == len(nav["nodes"]) and st["edges"] == len(nav["edges"]) and st["grid"] == (1 if grid else 0),
          "the robot reports the size of its map")
    check(sim.robot.nav_crc == zlib.crc32(nav_txt) and (not grid or sim.robot.grid == grid),
          "the files arrived unchanged (sent in pieces)")

    # ---- settings ----
    link.set_settings({"vCruise": 9999, "cliffOn": False, "unknown": 3})
    check(wait_for(lambda: link.settings["vCruise"]["v"] == 400 and link.settings["cliffOn"]["v"] == 0),
          "settings are changed; the robot answers with the limited values")

    # ---- manual driving, dead-man ----
    rev = link.rev["status"]
    link.key("8")
    check(wait_for(lambda: link.status["s"] == "MANUAL" and link.status["x"] > 20), "a key drives the robot by hand")
    check(wait_for(lambda: link.status["s"] == "IDLE", 3), "it stops by itself when the keys stop (dead-man)")
    check(link.rev["status"] - rev >= 5, "status updates keep coming")
    ok, err = link.command("at home", wait=2)
    check(ok and wait_for(lambda: link.pose()[:2] == (0, 0)), "\"at home\" puts the robot back on the homebase")

    # ---- after a reset on the way the position must be confirmed ----
    for unsure, error in ((1, "position_unconfirmed"), (2, "position_unknown")):
        sim.robot.pose_unsure = unsure
        check(wait_for(lambda: link.status.get("pu") == unsure), f"the status reports pu {unsure}")
        seq = link.last_event_seq()
        link.goto(goal_name)
        check(wait_for(lambda: any(d and d.get("error") == error for _, d, _ in link.events_after(seq)))
              and link.status["s"] == "IDLE", f"the robot does not drive: {error}")
        link.command("confirm" if unsure == 1 else "at home", wait=2)
        check(wait_for(lambda: link.status.get("pu") == 0), "... until the position is " +
              ("confirmed" if unsure == 1 else "set"))

    # ---- driving to a location ----
    expected = route_points(nav, 0, goal)
    ok, err = link.goto(goal_name)
    check(ok, f"goto {goal_name} is acknowledged")
    check(wait_for(lambda: link.status["s"] == "FOLLOW" and link.status["tgt"] == goal_name),
          "the robot drives and names its target")
    check(wait_for(lambda: len(link.path["pts"]) == len(expected) and link.path["src"] == "nav"),
          f"the route arrives with all {len(expected)} points, marked as a map route")
    check(link.route() == link.path["pts"] and link.target == goal_name, "the link knows the route in progress and its goal")
    worst = max(max(abs(a[0] - b[0]), abs(a[1] - b[1])) for a, b in zip(link.path["pts"], expected))
    check(worst <= 5.0, f"route points match within the centimetre grid ({worst:.1f} mm)")

    ok, message = link.upload({"nav.txt": nav_txt})
    check(not ok and "busy" in message, "no map upload while the robot drives")

    link.stop()
    check(wait_for(lambda: link.status["s"] == "IDLE") and
          wait_for(lambda: any(e.get("event") == "aborted" for e in events)), "STOP aborts the drive")
    check(wait_for(lambda: link.route() == [] and link.path["src"] == "path"), "the aborted route is taken off the map")

    # stopped on the way: the next goto starts where the robot stands, not at a location
    link.command("at home", wait=2)
    wait_for(lambda: link.pose()[:2] == (0, 0))
    check(wait_for(lambda: link.location == "home"), "the robot reports the location it stands on")
    link.goto(goal_name)
    wait_for(lambda: link.status["s"] == "FOLLOW" and math.hypot(*link.pose()[:2]) > 400, 30)
    link.stop()
    wait_for(lambda: link.status["s"] == "IDLE")
    check(wait_for(lambda: link.location is None), "between two locations it reports none")
    x0, y0, _ = link.pose()
    events.clear()
    link.goto("home")
    check(wait_for(lambda: len(link.route()) > 1) and math.dist(link.route()[0], (x0, y0)) < 300 and
          len(link.route()) < len(expected),
          "a goto from the middle of a path starts at the robot, not at a location")
    check(wait_for(lambda: any(e.get("event") == "arrived" and e.get("mark") == "home" for e in events), 60),
          "... and the robot arrives")
    ok, err = link.at(goal_name, heading_deg=90)
    check(ok and wait_for(lambda: link.location == goal_name and abs(link.pose()[2] - 90) < 0.2),
          "\"at <location>\" with a heading sets the pose")

    link.command("at home", wait=2)
    wait_for(lambda: link.pose()[:2] == (0, 0))
    events.clear()
    link.goto(goal_name)
    node = nav["nodes"][goal]
    check(wait_for(lambda: any(e.get("event") == "arrived" and e.get("mark") == goal_name for e in events), 60),
          f"the robot arrives at {goal_name}")
    wait_for(lambda: link.status["s"] == "IDLE")
    x, y, _ = link.pose()
    check(abs(x - node["x"]) < 2 and abs(y - node["y"]) < 2, "its reported position is the location")

    ok, err = link.goto("no such place")
    check(ok and wait_for(lambda: any(e.get("error") == "unknown_location" for e in events)),
          "an unknown location is reported by the robot as an event")

    check(not sim.robot.unexpected, f"the robot gets no audio/state/mood messages ({sim.robot.unexpected})")
    server.broadcast_state("speaking")
    server.broadcast_mood("happy")
    time.sleep(0.3)
    check(not sim.robot.unexpected, "broadcasts for audio devices skip the robot")

    # ---- disconnect ----
    result = {}
    waiter = threading.Thread(target=lambda: result.update(r=link.command("list", wait=5)))

    async def swallow(msg):                      # the robot stops answering
        return None
    sim.robot.on_text = swallow
    waiter.start()
    time.sleep(0.3)
    sim.stop()
    waiter.join(6)
    check(result.get("r") == (False, "robot disconnected"), "a waiting command ends when the robot disconnects")
    check(wait_for(lambda: not link.connected and not link.responding), "the lost connection is noticed")
    check(link.status.get("s") == "IDLE", "the last known status stays available")

    sim2 = SimThread(port, "secret")
    check(wait_for(lambda: link.responding) and not link.status["nav"]["ok"], "a robot can connect again")

    # ---- settings set here survive a robot that lost them (sim2 starts with its defaults) ----
    with open(kept, encoding="utf-8") as f:
        stored = json.load(f)
    check(stored == {"cliffOn": False, "vCruise": 400},
          f"the settings set here are kept with the values the robot uses ({stored})")
    check(wait_for(lambda: link.settings.get("vCruise", {}).get("v") == 400 and link.settings["cliffOn"]["v"] == 0),
          "a robot that comes back with other values gets them again")
    check(any(d and d.get("event") == "settings_restored" and d["values"].get("vCruise") == 400
              and d["robot"].get("vCruise") == 100 for _, d, _ in link.events_after(-1)),
          "... and the Robot tab is told (event settings_restored)")
    sim2.stop()

    print("FAILED" if fails else "all tests passed")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
