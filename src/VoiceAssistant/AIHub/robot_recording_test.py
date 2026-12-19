"""
Test of the sensor recording (robofriend/robot_recording.py) against the
simulated robot (robot_sim.py): the robot drives over the map while its
distance sensor is recorded, and the file is read back.

    python robot_recording_test.py

The simulated sensor is made from the drivable grid of the map, so this
tests the recording, not what a real sensor delivers. The map exported by
the navigation editor (../PathFollower/floorplan/nav) must exist.
"""

import json
import os
import shutil
import sys
import tempfile

from robofriend import robot_recording
from robofriend.remote_audio import RemoteAudioServer
from robofriend.robot_link import RobotLink
from robofriend.robot_log import RobotLog
from robofriend.robot_map import RobotMap
from robot_link_test import SimThread, free_port, wait_for

HERE = os.path.dirname(os.path.abspath(__file__))
FLOORPLAN = os.path.join(HERE, "..", "PathFollower", "floorplan")

fails = 0


def check(ok, what):
    global fails
    print(("PASS  " if ok else "FAIL  ") + what)
    if not ok:
        fails += 1


def main():

    if not os.path.exists(os.path.join(FLOORPLAN, "nav", "grid.bin")):
        print("No exported map with a grid in", FLOORPLAN)
        return 1

    # ---- the frame format ----
    zones = {27: (5, 1070, -30, 150), 0: (255, 0, 0, 0), 63: (9, 400, 200, -5)}
    data = robot_recording.pack_frame(123456, 1500, -250, -90.5, "FOLLOW", True, zones, raw=(1400, -200, -88.25))
    frame = robot_recording.parse_frame(data)
    check(len(data) == robot_recording.FRAME_BYTES == 478 and frame == {
        "t": 123456, "x": 1500, "y": -250, "th": -90.5, "s": "FOLLOW", "f": 1, "r": [1400, -200, -88.25],
        "z": [[27, 5, 1070, -30, 150], [63, 9, 400, 200, -5]]}, "a frame is packed and read back; empty zones are left out")
    check(robot_recording.parse_frame(data[:-1]) is None and robot_recording.parse_frame(b"SCAN" + data[4:]) is None,
          "frames of another size or kind are ignored")

    old = robot_recording.parse_frame(data[:468])
    check(old is not None and "r" not in old and old["z"] == frame["z"], "frames of firmware before 0.8.2 are still read")

    rec = robot_recording.Recording()
    rec.add(frame)
    # robot at (1500, -250) facing -90.5 deg: 1070 mm ahead and 30 mm to the right is (1461, -1320)
    check(rec.cells == {(48, -44): 1},
          f"a valid point at wall height lands in the right cell of the homebase frame; invalid ones are dropped: {rec.cells}")

    # the side sensors (firmware 0.9.0 / 0.9.1): the same frame tagged "TOFS" / "TOFL"; their points are drawn,
    # the track is not extended
    sdata = robot_recording.pack_frame(123500, 1600, -250, -90.5, "FOLLOW", False, {5: (5, 45, -1200, 300)}, side="right")
    ldata = robot_recording.pack_frame(123500, 1600, -250, -90.5, "FOLLOW", False, {5: (5, 45, 1200, 300)}, side="left")
    sframe, lframe = robot_recording.parse_frame(sdata), robot_recording.parse_frame(ldata)
    n_track = len(rec.track)
    rec.add(sframe)
    rec.add(lframe)
    check(sdata[:4] == b"TOFS" and ldata[:4] == b"TOFL" and sframe["k"] == "right" and lframe["k"] == "left"
          and "k" not in frame and len(rec.track) == n_track and len(rec.cells) == 3,
          "frames of the right and the left sensor are read, their points drawn, the track left alone")

    # ---- recording a drive ----
    port = free_port()
    server = RemoteAudioServer(host="127.0.0.1", port=port, token=None, accept_audio=False)
    link = RobotLink(server)
    server.start()
    folder = tempfile.mkdtemp(prefix="tofrec_")

    check(link.record_start(folder) == (False, "robot not connected"), "no recording without a robot")

    sim = SimThread(port, None, nav_dir=os.path.join(FLOORPLAN, "nav"), speed=6.0)
    check(wait_for(lambda: link.responding and link.location == "home"), "the simulated robot connects")
    check(link.status.get("rec") == 0 and not link.recording_on, "the status says that nothing is recorded")

    world = RobotMap(FLOORPLAN)
    place = world.names(junctions=False)[-1]

    ok, err = link.record_start(folder)
    check(ok and link.recording_on and wait_for(lambda: link.status.get("rec") == 1), f"recording starts {err}")
    link.goto(place)
    check(wait_for(lambda: link.state == "FOLLOW") and wait_for(lambda: link.state == "IDLE" and link.location == place, 120),
          f"the robot drives to {place} meanwhile")
    live = link.recording
    frames = live.frames
    rec = link.record_stop()
    check(rec is live and not link.recording_on and wait_for(lambda: link.status.get("rec") == 0), "recording stops")
    check(frames > 50 and len(rec.cells) > 50 and len(rec.track) > 10, f"frames, points and the way were collected: {rec.summary()}")

    again = wait_for(lambda: False, 0.5) or link.recording.frames
    check(again == rec.frames, "no more frames arrive after the stop")

    with open(rec.file, encoding="utf-8") as f:
        lines = f.read().splitlines()
    head = json.loads(lines[0])
    check(head["type"] == "tofrec" and head["robot"] == "sim" and head["firmware"].endswith("-sim") and len(lines) == rec.frames + 1,
          "the file has a header line and one line per frame")

    loaded = robot_recording.load(rec.file)
    check(loaded.frames == rec.frames and loaded.cells == rec.cells and loaded.track == rec.track,
          "the file read back gives the same picture")

    # The simulated walls are where the robot cannot drive: no point lies on a path of the map.
    on_path = 0
    for e in world.nav["edges"]:
        for x, y in e["pts"]:
            if (int(x // robot_recording.CELL_MM), int(y // robot_recording.CELL_MM)) in rec.cells:
                on_path += 1
    check(on_path == 0, "the recorded points are in the frame of the map (none lies on a path)")

    with open(os.path.join(folder, "cut.jsonl"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines[:20]) + "\n" + lines[20][:30])
    check(robot_recording.load(os.path.join(folder, "cut.jsonl")).frames == 19, "a file cut off in the middle of a line is still read")
    try:
        robot_recording.load(os.path.join(FLOORPLAN, "nav", "nav.txt"))
        check(False, "another file is refused")
    except ValueError:
        check(True, "another file is refused")

    # ---- the robot disappears while recording ----
    link.record_start(folder)
    wait_for(lambda: link.recording.frames > 5)
    sim.stop()
    check(wait_for(lambda: not link.connected) and not link.recording_on, "a lost connection ends the recording")

    # ---- firmware 0.9.3: the side sensors' yaw calibration goes into the header ----
    rec = robot_recording.Recorder(os.path.join(folder, "hdr"), {"robot": "sim"})
    link.recording = rec
    rec.add({"t": 1, "x": 0, "y": 0, "th": 0.0, "s": "FOLLOW", "f": 1, "z": []})
    ws_was, link._ws = link._ws, "hdr-test"
    link.on_message("hdr-test", {"type": "event", "seq": 10 ** 6, "line":
                    '{"event":"tofrec","on":1,"side":{"right":{"yaw_deg":-89.5,"yawcal":1,"yaw_sig_deg":0.3}}}'})
    link._ws = ws_was
    rec.add({"t": 2, "x": 5, "y": 0, "th": 0.0, "s": "FOLLOW", "f": 1, "z": []})
    rec.close()
    back = robot_recording.load(rec.file)
    check(back.meta.get("side", {}).get("right", {}).get("yawcal") == 1 and back.meta["robot"] == "sim"
          and back.frames == 2, "the yaw calibration is written into the header, the frames stay intact")
    big = robot_recording.Recorder(os.path.join(folder, "hdr"), {})
    check(not big.update_meta(note="x" * 2000) and "note" not in big.meta, "what does not fit into the header is refused")
    big.close()
    link.recording = None

    # ---- the robot restarts while recording, the old connection is never closed (a crash) ----
    log = RobotLog(os.path.join(folder, "logs"))
    link.log = log
    link._boot = None                            # forget the simulated robot
    hello = {"fw": "x", "boot": 1, "limits": {}}
    link.on_connect("old", "sim", hello, "a")
    link.on_message("old", {"type": "status", "s": "MANUAL", "mem": {"free": 1000}})
    link.recording = robot_recording.Recorder(folder, {})
    link.on_connect("new", "sim", dict(hello, boot=2), "a")
    check(not link.recording_on, "a robot that restarted without closing the connection ends the recording")
    link.on_message("new", {"type": "event", "seq": 1, "line": '{"event":"reset","reason":"brownout"}'})
    for _ in range(5):
        link.on_message("new", {"type": "status", "s": "FOLLOW"})
    log.close()
    with open(log.path, encoding="utf-8") as f:
        entries = [json.loads(line) for line in f]
    check([e["kind"] for e in entries] == ["connect", "status", "restart", "connect", "event", "status"],
          f"the log holds connections, the restart, events and not every status: {[e['kind'] for e in entries]}")
    check(entries[2]["last_status"]["mem"]["free"] == 1000 and entries[3]["restarted"] and
          entries[4]["data"]["reason"] == "brownout", "... with the last status before the restart and the reset reason")

    shutil.rmtree(folder, ignore_errors=True)

    print("FAILED" if fails else "all tests passed")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
