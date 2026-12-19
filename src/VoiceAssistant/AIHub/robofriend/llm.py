"""
The robot's "brain": talks to the language model (Ollama).

Every answer is requested as JSON with a fixed schema (Ollama structured
output), so the model can rate how the user treated the robot (which
changes the mood) and ask for actions in addition to the spoken reply:

    {"user_tone": "kind",
     "actions": [{"type": "skill", "target": "kitchen_light", "command": "turn_on"}],
     "reply": "Fine, the kitchen light is on."}
"""

import json
import threading
import time
from dataclasses import dataclass, field

import ollama

from .memory import CATEGORIES
from .personality import TONES

ACTION_TYPES = ("remember", "forget", "set_speaker", "skill")

RESPONSE_FORMAT = """\
RESPONSE FORMAT:
Always answer with a JSON object {"user_tone": ..., "actions": [...], "reply": ...}
- user_tone: how the user treated you in this message: kind, neutral or rude (see MOOD CHANGES).
- actions: a list, usually EMPTY. Only add an action when it is really needed:
  {"type": "remember", "category": "person|place|object|note", "name": "...", "fact": "...", "save_image": false}
     ONLY when the user asks you to remember or note something ("remember that ...", "merk dir ...").
     person: name = the person's name, fact = what to remember about them.
     place/object: name = short name of the thing, fact = where it is or what it looks like.
     save_image = true only if a camera picture is attached and should be kept
     (e.g. "remember my face", "remember this place"). An entry can have several photos:
     for "add another photo of X" use the existing name of X, fact may be empty.
  {"type": "forget", "category": "...", "name": "..."}
     only when the user explicitly asks you to forget something.
  {"type": "set_speaker", "name": "..."}
     when the user tells you their name, or you recognize them on the camera picture.
     This already stores the person: no remember action is needed for the name alone.
  {"type": "skill", "target": "...", "command": "...", "value": 50}
     to operate a device (see DEVICES) or to drive yourself (see YOUR BODY);
     value only for commands that need one.
- reply: what you say. It is spoken aloud, so plain conversational text only."""


_SMALL_WORDS = {"the", "and", "has", "have", "had", "was", "are", "is", "now", "with", "for",
                "his", "her", "their", "its", "not", "any", "more", "also", "very", "who", "that"}


def _words(text):
    """Content words of a fact (lower case, without short and very common words)."""
    import re
    return {w for w in re.findall(r"[a-zäöüß0-9]+", text.lower())
            if len(w) > 2 and w not in _SMALL_WORDS}


@dataclass
class Answer:
    tone: str                       # kind / neutral / rude
    reply: str
    actions: list = field(default_factory=list)


class Brain:

    def __init__(self, personality, memory, skills, model, num_ctx, temperature,
                 max_tokens, keep_alive, history_max_messages, memory_max_chars,
                 language_names):

        self.personality = personality
        self.memory = memory
        self.skills = skills
        self.robot_skill = None      # robot_skill.RobotSkill: driving by voice (set by the start script)
        self.model = model
        self.keep_alive = keep_alive
        self.history_max = history_max_messages
        self.memory_max_chars = memory_max_chars
        self.language_names = language_names

        # Keep num_ctx constant: a change makes Ollama reload the model.
        self.options = {"temperature": temperature, "num_ctx": num_ctx,
                        "num_predict": max_tokens}

        self.history = []            # [{"role": "user"|"assistant", "content": str}]

    # --------------------------------------------------------
    # Prompt and schema
    # --------------------------------------------------------

    def _schema(self):

        action = {
            "type": "object",
            "properties": {
                "type": {"type": "string", "enum": list(ACTION_TYPES)},
                "category": {"type": "string", "enum": list(CATEGORIES)},
                "name": {"type": "string"},
                "fact": {"type": "string"},
                "save_image": {"type": "boolean"},
            },
            "required": ["type"],
        }

        targets, commands = [], []
        has_devices = bool(self.skills and self.skills.devices)

        if has_devices:
            targets += self.skills.targets()
            commands += self.skills.command_names()

        robot = self._robot_skill()
        if robot:
            from .robot_skill import COMMANDS, TARGET
            targets.append(TARGET)
            commands += [c for c in COMMANDS if c not in commands]

        # Ollama only lets the model write the properties in the order given
        # here. "target" and "command" must come before their arguments:
        # otherwise the model, which writes them first, can no longer add
        # "value" or "location" (go_to arrived without a place).
        if targets:
            action["properties"]["target"] = {"type": "string", "enum": targets}
            action["properties"]["command"] = {"type": "string", "enum": commands}
        else:
            action["properties"]["type"]["enum"] = [t for t in ACTION_TYPES if t != "skill"]

        if has_devices:
            action["properties"]["value"] = {"type": "number"}
        if robot:
            action["properties"]["location"] = {"type": "string", "enum": robot.locations()}
            action["properties"]["facing"] = {"type": "string", "enum": robot.locations()}

        # Property order matters: the rating first (the reply can already
        # follow the new mood), the reply last (can refer to the actions).
        return {
            "type": "object",
            "properties": {
                "user_tone": {"type": "string", "enum": list(TONES)},
                "actions": {"type": "array", "items": action},
                "reply": {"type": "string"},
            },
            "required": ["user_tone", "actions", "reply"],
        }

    def _robot_skill(self):
        """The robot skill if it can be used now (switched on, map with locations)."""

        robot = self.robot_skill

        return robot if robot is not None and robot.enabled and robot.locations() else None

    def _system_prompt(self, user_text, speaker):

        mood = self.personality.mood

        parts = [
            self.personality.prompt(),
            RESPONSE_FORMAT,
            f"Current date and time: {time.strftime('%A, %Y-%m-%d %H:%M')}.",
            (f"You are talking to {speaker}." if speaker else
             "You do not know who you are talking to. If it matters, ask for their name."),
            self.memory.context(user_text, speaker, self.memory_max_chars),
        ]

        if self.skills:
            parts.append(self.skills.prompt(mood))

        robot = self._robot_skill()
        if robot:
            parts.append(robot.prompt(mood))

        return "\n\n".join(p for p in parts if p)

    def _language(self, lang):
        return self.language_names.get(lang, "English")

    # --------------------------------------------------------
    # Requests
    # --------------------------------------------------------

    def _chat(self, messages, schema=None, temperature=None, think=False, max_tokens=None):

        start = time.time()

        response = ollama.chat(
            model=self.model,
            messages=messages,
            think=think,                  # normally off: fast voice replies
            format=schema,
            options={**self.options,
                     **({} if temperature is None else {"temperature": temperature}),
                     **({} if max_tokens is None else {"num_predict": max_tokens})},
            keep_alive=self.keep_alive,
        )

        content = (response.message.content or "").strip()

        tokens = getattr(response, "eval_count", None)
        prompt_tokens = getattr(response, "prompt_eval_count", None)
        print(f"[OLLAMA] {time.time() - start:.2f}s, prompt {prompt_tokens} / "
              f"answer {tokens} tokens")

        return content

    def warm_up(self, max_seconds, with_image=False):
        """
        Load the model and use it once, with the real prompt and (with_image)
        a picture. Returns True when the model is ready.

        After an update of Ollama or of the graphics driver, CUDA compiles
        Ollama's GPU code again when it is first used: one to three minutes in
        which a request seems to hang. The result is kept on disk.

        The requests run in a thread: the progress can be shown, and CTRL+C
        works (on Windows it does not interrupt a waiting request).
        """

        errors = []

        def work():
            try:
                messages = [{"role": "system", "content": self._system_prompt("Hello", None)},
                            {"role": "user", "content": "Hello"}]
                self._chat(messages, self._schema(), max_tokens=20)

                if with_image:       # pictures use GPU code of their own
                    import io
                    from PIL import Image
                    jpeg = io.BytesIO()
                    Image.new("RGB", (640, 480), (90, 120, 150)).save(jpeg, "JPEG")
                    messages[1]["images"] = [jpeg.getvalue()]
                    self._chat(messages, self._schema(), max_tokens=20)
            except Exception as error:  # noqa: BLE001
                errors.append(error)

        print(f"\n[OLLAMA] Loading {self.model}...")

        start = time.time()
        thread = threading.Thread(target=work, name="ollama-warm-up", daemon=True)
        thread.start()
        next_message = 15

        while thread.is_alive():
            thread.join(0.2)
            seconds = time.time() - start

            if thread.is_alive() and seconds >= max_seconds:
                print(f"[OLLAMA] WARNING: not ready after {seconds:.0f}s, starting anyway. "
                      "The first answer can take long.")
                return False

            if thread.is_alive() and seconds >= next_message:
                if next_message == 15:
                    print("[OLLAMA] This takes longer than usual. After an update of Ollama or of the "
                          "graphics driver the GPU code\n         is compiled again: one to three "
                          "minutes, only once. Please wait...")
                else:
                    print(f"[OLLAMA] Still working ({seconds:.0f}s)...")
                next_message += 15

        if errors:
            print("[OLLAMA] WARNING: the warm-up failed:", repr(errors[0]))
            return False

        print(f"[OLLAMA] Model ready ({time.time() - start:.0f}s).")
        return True

    @staticmethod
    def _parse(content):

        try:
            data = json.loads(content)
        except ValueError:
            print("[OLLAMA] Answer is not valid JSON, using it as text.")
            return Answer("neutral", content, [])

        actions = [a for a in data.get("actions") or [] if isinstance(a, dict) and a.get("type")]

        return Answer(
            tone=data.get("user_tone") if data.get("user_tone") in TONES else "neutral",
            reply=str(data.get("reply") or "").strip(),
            actions=actions,
        )

    def ask(self, text, lang, speaker=None, image=None, reference_photos=None, note=None):
        """
        One user message -> Answer (user tone, actions, reply), or None on error.
        image: live JPEG from the camera. reference_photos: [(name, jpeg)] of
        known persons, sent along for "who is this?" questions.
        note: a system note added to this message only (e.g. "you just tilted your camera up").
        Pictures and notes are not kept in the history.
        """

        language = self._language(lang)
        hint = f"(Answer in {language}.)"
        images = []

        if image:
            images.append(image)
            hint = ("(The attached picture was just taken live by your own camera. "
                    f"Answer in {language}, based only on what you really see.)")

            if reference_photos:
                names = ", ".join(f"picture {i + 2} is {name}"
                                  for i, (name, _) in enumerate(reference_photos))
                images.extend(photo for _, photo in reference_photos)
                hint = ("(Picture 1 was just taken live by your own camera. The other pictures "
                        f"are stored photos of persons you know: {names}. If one of these persons "
                        "is clearly in picture 1, say who it is and send a set_speaker action. "
                        "If you are not sure, say so. "
                        f"Answer in {language}.)")

        if note:                                  # what the assistant did already (e.g. tilted the camera)
            hint = f"{note}\n{hint}"

        user_message = {"role": "user", "content": f"{text}\n\n{hint}"}
        if images:
            user_message["images"] = images

        messages = ([{"role": "system", "content": self._system_prompt(text, speaker)}]
                    + self.history + [user_message])

        print("[OLLAMA] Request" + (f" with {len(images)} picture(s)" if images else "")
              + f", mood {self.personality.mood}...")

        try:
            content = self._chat(messages, self._schema())
        except Exception as error:  # noqa: BLE001
            print("[OLLAMA ERROR]", repr(error))
            return None

        answer = self._parse(content)
        print(f"[OLLAMA] user_tone={answer.tone} actions={json.dumps(answer.actions, ensure_ascii=False)}")

        # Kept for follow_up(); added to the history by add_exchange().
        self._last_messages = messages
        self._last_content = content

        return answer

    def follow_up(self, results, lang):
        """
        Second request after actions whose results the robot must know
        (status queries, failures): returns the new reply text or None.
        results: list of strings, one per action.
        """

        language = self._language(lang)

        messages = self._last_messages + [
            {"role": "assistant", "content": self._last_content},
            {"role": "user", "content":
                "(System message, not from the user) Results of your actions:\n"
                + "\n".join(f"- {r}" for r in results)
                + f"\nNow answer the user's original question based on these results, "
                  f"in {language}, in one or two short sentences. Do not mention JSON or HTTP. "
                  "Stay in your current mood."},
        ]

        schema = {"type": "object", "properties": {"reply": {"type": "string"}},
                  "required": ["reply"]}

        try:
            content = self._chat(messages, schema)
            return str(json.loads(content).get("reply") or "").strip() or None
        except Exception as error:  # noqa: BLE001
            print("[OLLAMA ERROR] follow-up:", repr(error))
            return None

    # --------------------------------------------------------
    # Conversation history
    # --------------------------------------------------------

    def add_exchange(self, user_text, reply, had_image=False):

        self.history.append({"role": "user",
                             "content": user_text + (" [camera picture attached]" if had_image else "")})
        self.history.append({"role": "assistant", "content": reply})

        if len(self.history) > self.history_max:
            self.history = self.history[-self.history_max:]

    def clear_history(self):
        self.history = []

    def summarize(self, person, messages):
        """One or two sentences about a conversation with person (for memory)."""

        if not any(m["role"] == "user" for m in messages):
            return None

        transcript = "\n".join(
            f"{person if m['role'] == 'user' else self.personality.name}: {m['content']}"
            for m in messages)

        prompt = [
            {"role": "system", "content":
                "You write short notes for a robot's memory. Summarize the conversation below "
                f"in English, in at most two sentences, from the robot's point of view. Focus on "
                f"what is worth remembering about {person} (wishes, plans, facts, topics). "
                "No introduction, just the note."},
            {"role": "user", "content": transcript},
        ]

        try:
            return self._chat(prompt) or None
        except Exception as error:  # noqa: BLE001
            print("[OLLAMA ERROR] summary:", repr(error))
            return None

    def condense_facts(self, entry, known=None):
        """
        Merge the facts of a memory entry into fewer, non-overlapping facts.
        Returns a list of {"text", "date"}, or None if nothing should change.
        known: texts of important facts that are kept anyway (not repeated).

        Uses the model's thinking mode: much more reliable for this task
        (keeps everything, newest information wins), but takes 10-30 s, so
        it is only started from the GUI, in a background thread.
        """

        facts = entry["facts"]
        if len(facts) < 2:
            return None

        # Sorted oldest first and numbered: the dates alone are often equal.
        ordered = sorted(facts, key=lambda f: f["date"])
        notes = "\n".join(f"{i}. {f['text']}" for i, f in enumerate(ordered, 1))

        known_text = ""
        if known:
            known_text = ("\n\nAlready stored separately (do NOT repeat these, leave out notes "
                          "that only say the same):\n" + "\n".join(f"- {k}" for k in known))

        prompt = [
            {"role": "system", "content":
                "You maintain the long-term memory of a robot. You get numbered notes about one "
                "thing or person. Note 1 is the OLDEST, the last note is the NEWEST.\n"
                "Rewrite them as a short list of facts:\n"
                "- merge notes about the same topic, remove duplicates\n"
                "- if a newer note changes something (where something is now, a job, a plan, "
                "a wish, a preference), keep only the newer information\n"
                "- keep EVERY other piece of information (names, ages, dates, places, looks, "
                "pets, family, hobbies); do not invent anything\n"
                "- short phrases in English"},
            {"role": "user", "content": f"Notes about the {entry['category']} \"{entry['name']}\":\n"
                                        + notes + known_text},
        ]

        schema = {"type": "object",
                  "properties": {"facts": {"type": "array", "items": {"type": "string"}}},
                  "required": ["facts"]}

        try:
            content = self._chat(prompt, schema, temperature=0, think=True, max_tokens=4000)
            result = json.loads(content).get("facts") or []
        except Exception as error:  # noqa: BLE001
            print("[OLLAMA ERROR] condense:", repr(error))
            return None

        result = [str(f).strip() for f in result if str(f).strip()]

        # The small model sometimes repeats an important fact anyway: drop
        # facts whose content words are all contained in an important fact.
        if known:
            name_words = _words(entry["name"])
            known_words = [_words(k) - name_words for k in known]
            repeated = [f for f in result
                        if (_words(f) - name_words) and any((_words(f) - name_words) <= k
                                                            for k in known_words)]
            if repeated:
                print("[MEMORY] Already important, left out: " + " | ".join(repeated))
                result = [f for f in result if f not in repeated]

        # Sanity checks: nothing left, or no improvement.
        if not result or len(result) >= len(facts):
            print(f"[MEMORY] Condensing '{entry['name']}' gave {len(result)} facts - "
                  "kept the original.")
            return None

        return [{"text": text, "date": ordered[-1]["date"]} for text in result]
