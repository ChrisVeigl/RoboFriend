"""
Skills: REST requests the robot can send (configured in config/skills.yaml).

The language model chooses a device ("target") and a command; this module
turns that into the configured HTTP request. Works with the demo smart
home as well as Home Assistant or openHAB - only the YAML differs.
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


class SkillManager:

    def __init__(self, path):

        with open(path, encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}

        self.skills = {}
        self.devices = {}

        for name, skill in (cfg.get("skills") or {}).items():

            if not skill or not skill.get("enabled", True):
                continue

            self.skills[name] = skill

            for target, device in (skill.get("devices") or {}).items():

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

        print(f"[SKILLS] {len(self.skills)} skill(s), {len(self.devices)} device(s): "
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
