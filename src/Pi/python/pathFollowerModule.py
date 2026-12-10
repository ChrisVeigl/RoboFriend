# Bridge between the ESP32 PathFollower module (USB serial) and the Teensy.
#
# The PathFollower (src/VoiceAssistant/PathFollower) is plugged into the Pi.
# On its USB serial port it sends
#   "D <left> <right> <duration>"   wheel speeds  -> passed on to the Teensy
#   "S <left> <middle> <right>"     IR thresholds -> passed on to the Teensy
#   "C L|R|l|r <point> <duty>", "C S|E|X|?"  motor speed curves ("motorcal") -> passed on to the Teensy
#   everything else                 its log       -> printed on the console
# and it takes its console commands there (sendCommand("goto kitchen")).
#
# - The port is found by asking every free serial port for its "id"; the
#   search is repeated until the module is there, and again after it was
#   unplugged.
# - Safety: if the module stops talking while the wheels are turning for
#   it (crash, cable pulled), the motors are stopped.
# - The module repeats its stop command every second. Only the first stop
#   after a drive is passed on, so the repeats do not stop a movement that
#   was started from the keyboard, the web page or the tablet.
#
# Works with Python 2.7 and 3.

from __future__ import print_function

import re
import threading
import time

import serial

from . import serialPorts

BAUD = 115200
PROBE_SECONDS = 4.0             # opening the port restarts the ESP32: wait for it to boot
RETRY_SECONDS = 5.0
WATCHDOG_SECONDS = 2.5          # the module repeats a drive command every second
LOG_PREFIX = "[pathfollower] "

DRIVE = re.compile(r"^D(\s+-?\d{1,4}){0,3}$")
THRESHOLDS = re.compile(r"^S(\s+\d{1,5}){0,3}$")
CURVE = re.compile(r"^C(\s+[LRlr]\s+[0-7]\s+\d{1,4}|\s+[SEX?])$")

logDriveCommands = False        # True: print every command passed on to the Teensy

# globals
ser = None
port = None
thread = None
runFlag = True
write_lock = threading.Lock()
driving = False                 # the wheels are turning for the module
lastDriveTime = 0.0
searchReported = False


def _text(raw):
    """Bytes from the port -> printable ASCII text without the line end."""

    text = raw.decode("ascii", "replace").replace(u"\ufffd", "?")

    return str("".join(c if 32 <= ord(c) < 127 else "?" for c in text.rstrip("\r\n")))


def _toTeensy(command):
    from . import teensyCommunicator

    if logDriveCommands:
        print(LOG_PREFIX + "-> teensy: " + command)
    teensyCommunicator.sendSerial(command, False, True)


def _stopMotors(why):
    global driving

    if driving:
        driving = False
        print(LOG_PREFIX + why + ": motors stopped")
        _toTeensy("D")


def handleLine(line):
    """One line from the module: a command for the Teensy, or a log message."""

    global driving, lastDriveTime

    line = line.strip()
    if not line:
        return

    if DRIVE.match(line):
        values = [int(v) for v in line.split()[1:]]
        moving = len(values) >= 2 and (values[0] != 0 or values[1] != 0)
        if moving:
            from . import statusModule
            statusModule.setNonIdle()
            driving = True
            lastDriveTime = time.time()
            _toTeensy(line)
        elif driving:                       # the first stop after a drive; repeats are dropped
            driving = False
            _toTeensy(line)
    elif THRESHOLDS.match(line) or CURVE.match(line):
        _toTeensy(line)
    else:
        print(LOG_PREFIX + line)


def sendCommand(command):
    """Console command for the module ("goto kitchen", "!" = stop). Returns False if it is not connected."""

    with write_lock:
        if ser is None:
            return False
        try:
            ser.write((command.strip() + "\n").encode("ascii", "replace"))
            return True
        except Exception:
            return False


def isConnected():
    return ser is not None


def _open(name):
    """Opens a port without pulling the ESP32's reset lines where the adapter allows it."""

    s = serial.Serial()
    s.port = name
    s.baudrate = BAUD
    s.timeout = 0.2
    s.dtr = False
    s.rts = False
    s.open()

    return s


def _probe(name):
    """Returns the open port if the PathFollower answers on it, else None."""

    try:
        s = _open(name)
    except Exception:
        return None

    try:
        deadline = time.time() + PROBE_SECONDS
        nextAsk = 0.0
        while runFlag and time.time() < deadline:
            if time.time() >= nextAsk:
                s.write(b"\nid\n")
                nextAsk = time.time() + 1.0
            line = _text(s.readline())
            if '"dev":"pathfollower"' in line:
                print(LOG_PREFIX + line)
                return s
    except Exception:
        pass

    try:
        s.close()
    except Exception:
        pass

    return None


def connect():
    """Looks for the module on the free serial ports. Returns True if it was found."""

    global ser, port, searchReported

    for name in serialPorts.pathFollowerCandidates():
        s = _probe(name)
        if s is not None:
            with write_lock:
                ser, port = s, name
            serialPorts.claim("pathfollower", name)
            searchReported = False
            print("***Serial for PathFollower opened (" + name + ")***")
            return True

    if not searchReported:
        searchReported = True
        print("***PathFollower module not found on a serial port (it is looked for every "
              + str(int(RETRY_SECONDS)) + " s)***")

    return False


def _disconnect():
    global ser, port

    with write_lock:
        s, ser, port = ser, None, None
    serialPorts.release("pathfollower")
    try:
        if s is not None:
            s.close()
    except Exception:
        pass


def _run():
    while runFlag:
        if ser is None:
            if not connect():
                waitUntil = time.time() + RETRY_SECONDS
                while runFlag and time.time() < waitUntil:
                    time.sleep(0.2)
            continue

        try:
            raw = ser.readline()
        except Exception:
            raw = None

        if raw is None:
            if runFlag:
                print("***Serial for PathFollower lost***")
                _stopMotors("module unplugged")
            _disconnect()
            continue

        if raw:
            try:
                handleLine(_text(raw))
            except Exception as error:
                print(LOG_PREFIX + "error handling a line: " + str(error))

        if driving and time.time() - lastDriveTime > WATCHDOG_SECONDS:
            _stopMotors("no drive command for " + str(WATCHDOG_SECONDS) + " s")


def start():
    """Looks for the module once (so that the RFID reader gets the other port), then keeps listening."""

    global thread

    print("starting pathFollowerModule...")
    connect()
    thread = threading.Thread(target=_run)
    thread.daemon = True
    thread.start()


def stop():
    global runFlag

    print("stopping pathFollowerModule...")
    sendCommand("!")                        # the module stops driving its route
    runFlag = False
    _stopMotors("shutting down")
    if thread is not None:
        thread.join(1.0)
    _disconnect()
