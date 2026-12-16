"""
Prints device entries for the openhab skill in config/skills.yaml from the
items chosen with openhab_picker.py (config/openhab_selection.json). Paste
them under "devices:" and give them better ids / descriptions if needed.
Items that are already a device in skills.yaml are left out (--all: print
them too).

    python openhab\\selection_to_yaml.py [--all]
"""

import argparse
import json
import os
import re
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SELECTION = os.path.join(HERE, "..", "config", "openhab_selection.json")
SKILLS = os.path.join(HERE, "..", "config", "skills.yaml")

KINDS = {"Switch": "switch", "Dimmer": "dimmer", "Color": "dimmer", "Rollershutter": "rollershutter"}


def configured():
    """openHAB items and device ids that are already in skills.yaml (all skills)."""
    with open(SKILLS, encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}
    items, ids = set(), set()
    for skill in (cfg.get("skills") or {}).values():
        for device_id, device in ((skill or {}).get("devices") or {}).items():
            ids.add(device_id)
            if (device or {}).get("item"):
                items.add(device["item"])
    return items, ids


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--all", action="store_true", help="also print items that are already in skills.yaml")
    args = p.parse_args()

    sys.stdout.reconfigure(encoding="utf-8")
    with open(SELECTION, encoding="utf-8") as f:
        items = json.load(f)["items"]

    have_items, have_ids = configured()
    new = [s for s in items if args.all or s["item"] not in have_items]
    known = sum(s["item"] in have_items for s in items)
    print(f"# {len(items)} selected, {known} already in skills.yaml, {len(new)} printed")

    for s in new:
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
        if device_id in have_ids and s["item"] not in have_items:
            print(f"      # WARNING: device id '{device_id}' is already used in skills.yaml - choose another")
        print(f"      {device_id}:")
        print(f"        description: {description}")
        print(f"        item: {s['item']}")
        print(f"        kind: {kind}")


if __name__ == "__main__":
    main()
