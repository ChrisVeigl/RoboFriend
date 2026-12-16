"""
Skills: REST requests the robot can send (configured in config/skills.yaml).

The language model chooses a device ("target") and a command; this module
turns that into the configured HTTP request. Works with the demo smart
home as well as Home Assistant or openHAB - only the YAML differs.

Smart home variants: a skill with "smart_home: <name>" is only loaded when
<name> is the chosen variant (settings.SMART_HOME, --smart-home), so the
simulator and the real openHAB can share device ids such as "door".

openHAB devices: in a skill with "openhab: true" a device can be given as
an item ("item:", "kind:") instead of a list of commands; the commands are
then made from the kind (see OPENHAB_KINDS). Commands listed under
"commands:" are added to them or replace them (null removes one).
"""

import json
import urllib.error
import urllib.request
from dataclasses import dataclass

import yaml


@dataclass
class SkillResult:
    target: str
    command: str
    ok: bool
    detail: str             # short text for the log / the model
    report: bool            # True = give the result back to the model


@dataclass
class _Device:
    skill: str
    target: str
    description: str
    commands: dict


# Commands per kind of openHAB item: name -> (method, state body or None, value text, result)
_SET, _GET = "POST", "GET"
OPENHAB_KINDS = {
    "switch":        {"turn_on": (_SET, "ON", None), "turn_off": (_SET, "OFF", None)},
    # dimmers get percentages, also for on/off: some (e.g. the bedroom ceiling
    # light of the lab) ignore ON and OFF and only react to a brightness
    "dimmer":        {"turn_on": (_SET, "100", None), "turn_off": (_SET, "0", None),
                      "dim": (_SET, "{value}", "brightness in percent, 0 to 100")},
    "rollershutter": {"open": (_SET, "UP", None), "close": (_SET, "DOWN", None),
                      "stop": (_SET, "STOP", None),
                      "set_position": (_SET, "{value}", "percent closed, 0 = open, 100 = closed")},
    "door":          {"open": (_SET, "ON", None), "close": (_SET, "OFF", None)},
    "sensor":        {},
}
# openHAB item type -> kind (when the device gives no "kind")
_OPENHAB_TYPES = {"Switch": "switch", "Dimmer": "dimmer", "Color": "dimmer",
                  "Rollershutter": "rollershutter"}


def openhab_commands(item, kind):
    """The commands of an openHAB item of this kind; every kind can tell its state."""

    if kind not in OPENHAB_KINDS:
        raise ValueError(f"unknown openHAB kind '{kind}' (one of {', '.join(OPENHAB_KINDS)})")

    commands = {}
    for name, (method, body, value) in OPENHAB_KINDS[kind].items():
        commands[name] = {"method": method, "path": f"/rest/items/{item}", "body": body}
        if value:
            commands[name]["value"] = value
    commands["status"] = {"method": _GET, "path": f"/rest/items/{item}/state", "result": True,
                          "headers": {"Accept": "text/plain"}}   # /state is plain text only
    return commands


class SkillManager:

    def __init__(self, path, smart_home=None):

        with open(path, encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}

        self.skills = {}
        self.devices = {}

        for name, skill in (cfg.get("skills") or {}).items():

            if not skill or not skill.get("enabled", True):
                continue

            variant = skill.get("smart_home")
            if variant and smart_home and variant != smart_home:
                continue

            self.skills[name] = skill

            for target, device in (skill.get("devices") or {}).items():

                if skill.get("openhab") and device.get("item"):
                    kind = device.get("kind") or _OPENHAB_TYPES.get(device.get("type"), "sensor")
                    commands = openhab_commands(device["item"], kind)
                    for command, spec in (device.get("commands") or {}).items():
                        if spec is None:
                            commands.pop(command, None)
                        else:
                            commands[command] = spec
                    device = {**device, "commands": commands}

                if target in self.devices:
                    print(f"[SKILLS] WARNING: device '{target}' defined twice, using '{name}'")

                for command, spec in (device.get("commands") or {}).items():
                    body = spec.get("body")
                    if isinstance(body, dict) and any(isinstance(k, bool) for k in body):
                        print(f"[SKILLS] WARNING: {target}.{command}: body key read as true/false - "
                              'quote keys like "on" in skills.yaml')

                self.devices[target] = _Device(
                    skill=name,
                    target=target,
                    description=device.get("description", ""),
                    commands=device.get("commands") or {},
                )

        print(f"[SKILLS] {len(self.skills)} skill(s) ({', '.join(self.skills) or '-'}), "
              f"{len(self.devices)} device(s): "
              + ", ".join(self.devices))

    # --------------------------------------------------------
    # For the language model
    # --------------------------------------------------------

    def allowed(self, skill_name, mood):
        moods = self.skills[skill_name].get("allowed_moods")
        return moods is None or mood in moods

    def targets(self):
        return sorted(self.devices)

    def command_names(self):
        return sorted({c for d in self.devices.values() for c in d.commands})

    def prompt(self, mood):
        """
        Skill section of the system prompt. All devices are listed in every
        mood: a user who is nice to a grumpy robot may cheer it up and get
        help in the same message. The mood is checked again on execution.
        """

        if not self.devices:
            return ""

        lines = ['DEVICES you can operate with a "skill" action (target: commands):']

        for d in self.devices.values():
            cmds = []
            for name, spec in d.commands.items():
                cmds.append(f"{name} (value: {spec['value']})" if spec.get("value") else name)
            lines.append(f"- {d.target} ({d.description}): {', '.join(cmds)}")

        for name, skill in self.skills.items():
            moods = skill.get("allowed_moods")
            if moods:
                ok = "allowed" if mood in moods else "NOT allowed right now"
                lines.append(f"Operating {skill.get('description', name)} is only possible when your "
                             f"mood is {' or '.join(moods)} ({ok}). Otherwise refuse "
                             "and do not send the skill action.")

        lines.append('Use "status" commands to find out the state of a device; '
                     "you will get the result and can then answer.")

        return "\n".join(lines)

    # --------------------------------------------------------
    # Execution
    # --------------------------------------------------------

    @staticmethod
    def _fill(template, value):
        """Replace {value} in strings / nested structures; keep numbers numeric."""

        if isinstance(template, str):
            if template == "{value}":
                return value
            return template.replace("{value}", "" if value is None else str(value))

        if isinstance(template, dict):
            return {k: SkillManager._fill(v, value) for k, v in template.items()}

        if isinstance(template, list):
            return [SkillManager._fill(v, value) for v in template]

        return template

    def execute(self, target, command, value=None, mood=None):

        device = self.devices.get(target)

        if device is None:
            return SkillResult(target, command, False, f"unknown device '{target}'", True)

        if mood is not None and not self.allowed(device.skill, mood):
            return SkillResult(target, command, False,
                               f"not done: you refuse this while you are {mood}", True)

        spec = device.commands.get(command)

        if spec is None:
            return SkillResult(target, command, False,
                               f"device '{target}' has no command '{command}'", True)

        if spec.get("value") and value is None:
            return SkillResult(target, command, False, f"command '{command}' needs a value", True)

        if isinstance(value, float) and value.is_integer():
            value = int(value)

        skill = self.skills[device.skill]
        method = spec.get("method", "POST").upper()
        url = skill["base_url"].rstrip("/") + self._fill(spec.get("path", ""), value)
        headers = {**(skill.get("headers") or {}), **(spec.get("headers") or {})}
        body = self._fill(spec.get("body"), value)

        data = None
        if body is not None:
            if isinstance(body, (dict, list)) or "json" in headers.get("Content-Type", "json"):
                data = json.dumps(body).encode("utf-8") if not isinstance(body, str) else body.encode("utf-8")
            else:
                data = str(body).encode("utf-8")

        print(f"[SKILL] {method} {url}" + (f"  {data.decode('utf-8')}" if data else ""))

        request = urllib.request.Request(url, data=data, method=method, headers=headers)

        try:
            with urllib.request.urlopen(request, timeout=skill.get("timeout", 5)) as response:
                text = response.read().decode("utf-8", "replace")[:600]
                return SkillResult(target, command, True, text or f"HTTP {response.status}",
                                   bool(spec.get("result")))

        except urllib.error.HTTPError as error:
            detail = f"HTTP {error.code}: {error.read().decode('utf-8', 'replace')[:200]}"
        except (urllib.error.URLError, OSError) as error:
            detail = f"not reachable ({getattr(error, 'reason', error)})"

        print(f"[SKILL] FAILED: {detail}")

        return SkillResult(target, command, False, detail, True)
