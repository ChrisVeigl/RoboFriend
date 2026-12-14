#!/usr/bin/env python3
"""
Translates the crash reports of the robot into source lines.

    python decode_crash.py                     the crashes in the newest robot log (../AIHub/logs)
    python decode_crash.py robot_20261215.jsonl
    python decode_crash.py --elf crash_elf/cacdc3f7.elf 400d1234 400d5678 ...      addresses of a "Backtrace:" line

The report names the firmware build it belongs to ("elf"); archive_elf.py keeps the ELF file of every build.
Needs the ESP32 toolchain of PlatformIO. No other packages.
"""

import argparse
import glob
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ELF_DIR = os.path.join(HERE, "crash_elf")
LOG_DIR = os.path.join(HERE, "..", "AIHub", "logs")

# Xtensa exception causes that are common in practice
CAUSES = {0: "illegal instruction", 2: "instruction fetch error", 3: "load/store error", 6: "division by zero",
          9: "unaligned access", 20: "jump to an invalid address", 28: "read from an invalid address (null pointer?)",
          29: "write to an invalid address (null pointer?)"}


def addr2line():
    home = os.environ.get("PLATFORMIO_CORE_DIR", os.path.join(os.path.expanduser("~"), ".platformio"))
    found = glob.glob(os.path.join(home, "packages", "toolchain-xtensa-esp32", "bin", "xtensa-esp32-elf-addr2line*"))
    if not found:
        sys.exit("xtensa-esp32-elf-addr2line not found: build the firmware with PlatformIO once")
    return found[0]


def decode(elf, addresses):
    # an address on the stack is the return address: the call is just before it
    adr = [f"0x{int(a.split(':')[0], 16) - (3 if i else 0):08x}" for i, a in enumerate(addresses)]
    out = subprocess.run([addr2line(), "-pfiaC", "-e", elf, *adr], capture_output=True, text=True, check=True)
    print(out.stdout.rstrip())


def main():
    ap = argparse.ArgumentParser(description="Crash reports of the robot -> source lines")
    ap.add_argument("--elf", help="firmware ELF file, for addresses given on the command line")
    ap.add_argument("what", nargs="*", help="a robot log file, or addresses (with --elf)")
    args = ap.parse_args()

    if args.elf:
        decode(args.elf, args.what)
        return 0

    files = args.what or sorted(glob.glob(os.path.join(LOG_DIR, "robot_*.jsonl")))[-1:]
    if not files:
        sys.exit("no robot log in " + os.path.normpath(LOG_DIR))

    count = 0
    for name in files:
        with open(name, encoding="utf-8") as f:
            for line in f:
                try:
                    entry = json.loads(line)
                except ValueError:
                    continue
                data = entry.get("data")
                if entry.get("kind") != "event" or not isinstance(data, dict):
                    continue
                if data.get("event") in ("reset", "before_reset"):
                    print(f"\n{entry['time']}  {json.dumps(data)}")
                if data.get("event") != "crash":
                    continue
                count += 1
                cause = data.get("cause")
                print(f"\n{entry['time']}  CRASH in task \"{data.get('task')}\", cause {cause} "
                      f"({CAUSES.get(cause, 'see the source line')}), address {data.get('vaddr')}"
                      + ("" if data.get("fresh") else "  (older crash, reported again)"))
                elf = os.path.join(ELF_DIR, f"{data.get('elf')}.elf")
                if os.path.isfile(elf):
                    decode(elf, data.get("bt", "").split() or [data.get("pc", "0")])
                else:
                    print(f"  {elf} is missing (the ELF file of that build). Addresses: {data.get('bt')}")
    print(f"\n{count} crash report(s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
