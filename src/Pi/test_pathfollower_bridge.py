"""
Test of the PathFollower bridge (python/pathFollowerModule.py) without
hardware: the ESP32 module and an RFID reader are played by pseudo
terminals, the Teensy by a list that records what would be sent to it.

    python3 test_pathfollower_bridge.py        (Linux; needs pyserial)
"""

from __future__ import print_function

import os
import pty
import select
import sys
import threading
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

# ---- stand-ins for the modules that need the robot's hardware ----
teensy = types.ModuleType("python.teensyCommunicator")
teensy.sent = []
teensy.sendSerial = lambda command, readResponse=False, quiet=False: teensy.sent.append((command, quiet))
status = types.ModuleType("python.statusModule")
status.nonIdle = 0


def setNonIdle():
    status.nonIdle += 1


status.setNonIdle = setNonIdle
sys.modules["python.teensyCommunicator"] = teensy
sys.modules["python.statusModule"] = status

import python.pathFollowerModule as bridge        # noqa: E402
import python.serialPorts as serialPorts          # noqa: E402

fails = 0


def check(ok, what):
    global fails
    print(("PASS  " if ok else "FAIL  ") + what)
    if not ok:
        fails += 1


def wait_for(condition, seconds=6.0):
    end = time.time() + seconds
    while time.time() < end:
        if condition():
            return True
        time.sleep(0.02)
    return False


class FakeDevice(object):
    """One end of a pseudo terminal; `answer` maps a received line to a reply."""

    def __init__(self, answer=None):
        self.master, slave = pty.openpty()
        self.port = os.ttyname(slave)
        self.answer = answer
        self.received = []
        self.alive = True
        thread = threading.Thread(target=self.read)
        thread.daemon = True
        thread.start()

    def read(self):
        buf = b""
        while self.alive:
            try:
                if not select.select([self.master], [], [], 0.05)[0]:
                    continue
                data = os.read(self.master, 256)
            except (OSError, ValueError):
                return
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                line = line.decode("ascii", "replace").strip()
                if line:
                    self.received.append(line)
                    reply = self.answer(line) if self.answer else None
                    if reply:
                        self.send(reply)

    def send(self, text):
        os.write(self.master, text.encode("ascii"))

    def close(self):
        self.alive = False
        time.sleep(0.15)                          # the reader has left os.read
        os.close(self.master)


def main():

    printed = []
    real_print = print

    def capture(*args, **kwargs):
        printed.append(" ".join(str(a) for a in args))
        real_print(*args, **kwargs)

    bridge.print = capture                        # what goes to the Pi's console

    # ---- lines from the module (no port needed) ----
    bridge.handleLine("D 0 0 0")
    check(teensy.sent == [], "a stop while nothing was driven by the module is not passed on")
    bridge.handleLine("D 120 -80 0")
    check(teensy.sent == [("D 120 -80 0", True)] and status.nonIdle == 1,
          "a drive command goes to the Teensy unchanged, quietly, and the robot counts as busy")
    bridge.handleLine("D 0 0 0")
    bridge.handleLine("D 0 0 0")
    check(teensy.sent[1:] == [("D 0 0 0", True)], "the first stop after a drive is passed on, the repeats are not")
    bridge.handleLine("S 300 400 300")
    check(teensy.sent[-1][0] == "S 300 400 300", "sensor thresholds are passed on")
    count = len(teensy.sent)
    for line in ('{"event":"arrived","name":"kitchen"}', "Drive carefully", "D 1 2 3 4 5", "D abc", "R", "DROP TABLE"):
        bridge.handleLine(line)
    check(len(teensy.sent) == count and printed[-6] == '[pathfollower] {"event":"arrived","name":"kitchen"}'
          and printed[-1] == "[pathfollower] DROP TABLE",
          "everything else is printed on the console and never reaches the Teensy")
    teensy.sent[:] = []

    # ---- finding the port ----
    rfid = FakeDevice()
    esp = FakeDevice(lambda line: '{"dev":"pathfollower","v":"0.6.0"}\r\n' if line == "id" else None)
    serialPorts.listPorts = lambda: [rfid.port, esp.port]
    serialPorts.usbVendors = lambda: {}
    serialPorts.findRfid = lambda: next((p for p in serialPorts.unclaimed()), None)
    bridge.PROBE_SECONDS = 1.5
    bridge.RETRY_SECONDS = 0.5
    bridge.WATCHDOG_SECONDS = 1.0

    bridge.start()
    check(bridge.isConnected() and bridge.port == esp.port and "id" in rfid.received,
          "the module is found by its answer to \"id\", after the other port did not answer")
    check(serialPorts.findRfid() == rfid.port, "the RFID reader gets the port that is left")
    serialPorts.claim("rfid", rfid.port)          # as rfidModule does

    # ---- through the port ----
    esp.send('{"status":"booting","dev":"pathfollower","v":"0.6.0"}\r\n\nD 100 100 0\n{"event":"goto"}\r\n')
    check(wait_for(lambda: teensy.sent == [("D 100 100 0", True)]) and wait_for(lambda: '[pathfollower] {"event":"goto"}' in printed),
          "drive lines between log lines: the drive goes to the Teensy, the log to the console")
    esp.send('{"event":"wait')                    # a drive line in the middle of a log line being printed
    esp.send('\nD 90 100 0\n')
    check(wait_for(lambda: teensy.sent[-1][0] == "D 90 100 0"), "a drive line that interrupts a log line is still recognised")
    esp.send("\nD 0 0 0\n")
    check(wait_for(lambda: teensy.sent[-1][0] == "D 0 0 0"), "stop")

    check(bridge.sendCommand("goto kitchen") and wait_for(lambda: "goto kitchen" in esp.received),
          "console commands reach the module (sendCommand)")

    # ---- the module falls silent while driving ----
    esp.send("\nD 100 100 0\n")
    wait_for(lambda: teensy.sent[-1][0] == "D 100 100 0")
    time.sleep(0.5)
    esp.send("\nD 100 100 0\n")                   # keep-alive
    time.sleep(0.7)
    check(teensy.sent[-1][0] == "D 100 100 0", "repeated drive commands keep the robot driving")
    check(wait_for(lambda: teensy.sent[-1][0] == "D", 3), "no drive command for a while: the motors are stopped")

    # ---- unplugged while driving, plugged in again ----
    esp.send("\nD 50 50 0\n")
    wait_for(lambda: teensy.sent[-1][0] == "D 50 50 0")
    esp.close()
    check(wait_for(lambda: teensy.sent[-1][0] == "D" and not bridge.isConnected(), 4),
          "module unplugged while driving: the motors are stopped")
    check(not bridge.sendCommand("goto kitchen"), "... and commands are refused")

    esp = FakeDevice(lambda line: '{"dev":"pathfollower","v":"0.6.0"}\r\n' if line == "id" else None)
    asked = len(rfid.received)
    serialPorts.listPorts = lambda: [rfid.port, esp.port]
    check(wait_for(lambda: bridge.isConnected() and bridge.port == esp.port, 8), "plugged in again: found again")
    check(len(rfid.received) == asked, "... without disturbing the port the RFID reader uses")

    # ---- shutdown ----
    esp.send("\nD 70 70 0\n")
    wait_for(lambda: teensy.sent[-1][0] == "D 70 70 0")
    bridge.stop()
    check(teensy.sent[-1][0] == "D" and wait_for(lambda: "!" in esp.received, 2),
          "shutdown stops the motors and tells the module to stop")

    real_print("FAILED" if fails else "all tests passed")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
