# Finds out which serial port belongs to which device.
#
# Three devices are plugged into the Pi:
#   Teensy (motors, sensors)     /dev/ttyACM*   USB vendor 16C0
#   RFID reader                  /dev/ttyUSB*
#   ESP32 PathFollower module    /dev/ttyUSB*   (CH340 / CP210x USB serial chip)
# The numbers of the ttyUSB ports depend on the order in which the devices
# were found, so the PathFollower is recognised by its answer to "id"
# (see pathFollowerModule.py), and the RFID reader gets the port that is left.
#
# Works with Python 2.7 and 3.

from __future__ import print_function

import glob
import re

TEENSY_VENDOR = 0x16C0
USB_SERIAL_VENDORS = (0x1A86, 0x10C4, 0x303A, 0x0403)      # CH340, CP210x, Espressif, FTDI

claimed = {}        # device name -> port


def listPorts():
    return sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/ttyACM*"))


def usbVendors():
    """{port: USB vendor id} for the ports whose vendor is known."""

    vendors = {}
    try:
        from serial.tools import list_ports
        for info in list_ports.comports():
            match = re.search(r"VID:PID=([0-9A-Fa-f]{4}):([0-9A-Fa-f]{4})", str(info[2]))
            if match:
                vendors[info[0]] = int(match.group(1), 16)
    except Exception:
        pass

    return vendors


def claim(name, port):
    claimed[name] = port


def release(name):
    claimed.pop(name, None)


def unclaimed():
    return [p for p in listPorts() if p not in claimed.values()]


def findTeensy():
    vendors = usbVendors()
    for port in listPorts():
        if vendors.get(port) == TEENSY_VENDOR:
            return port

    return "/dev/ttyACM0"


def pathFollowerCandidates():
    """Free ports that may be the PathFollower, the likely ones first."""

    vendors = usbVendors()
    ports = [p for p in unclaimed() if vendors.get(p) != TEENSY_VENDOR]

    return sorted(ports, key=lambda p: (vendors.get(p) not in USB_SERIAL_VENDORS, "ttyUSB" not in p, p))


def findRfid():
    """The first free ttyUSB port, or None."""

    for port in unclaimed():
        if "ttyUSB" in port:
            return port

    return None
