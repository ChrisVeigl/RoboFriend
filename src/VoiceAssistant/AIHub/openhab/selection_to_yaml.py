"""
Prints device entries for the openhab skill in config/skills.yaml from the
items chosen with openhab_picker.py (config/openhab_selection.json). Paste
them under "devices:" and give them better ids / descriptions if needed.

    python openhab\\selection_to_yaml.py
"""

import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SELECTION = os.path.join(HERE, "..", "config", "openhab_selection.json")

KINDS = {"Switch": "switch", "Dimmer": "dimmer", "Color": "dimmer", "Rollershutter": "rollershutter"}


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    with open(SELECTION, encoding="utf-8") as f:
        items = json.load(f)["items"]

    for s in items:
        label = s.get("label") or s["item"]
        room = (s.get("location") or "").split(" / ")[-1]
        tags = [t.lower() for t in s.get("tags") or []]
        kind = "door" if "door" in tags and s["type"] == "Switch" else KINDS.get(s["type"], "sensor")
        if s.get("readOnly"):
            kind = "sensor"
        device_id = s.get("id") or re.sub(r"[^a-z0-9]+", "_", label.lower()).strip("_")
        description = s.get("description") or (f"{label} ({room})" if room and room.lower() not in label.lower() else label)
        if kind == "rollershutter" and "0 = open" not in description:
            description += " (0 = open, 100 = closed)"
        print(f"      {device_id}:")
        print(f"        description: {description}")
        print(f"        item: {s['item']}")
        print(f"        kind: {kind}")


if __name__ == "__main__":
    main()
