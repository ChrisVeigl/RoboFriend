"""Robot personality and mood (loaded from config/personality.yaml)."""

import yaml

from .text_utils import contains_phrase

MOODS = ("grumpy", "neutral", "happy")        # ordered: worst ... best
TONES = ("kind", "neutral", "rude")           # how the user treated the robot


class Personality:

    def __init__(self, path):

        self.path = path
        self._load()
        self.mood = self.initial_mood
        self._neutral_count = 0

    def reload(self):
        """Read the YAML file again (e.g. after editing), keep the current mood."""
        self._load()

    def _load(self):

        path = self.path

        with open(path, encoding="utf-8") as f:
            cfg = yaml.safe_load(f)

        self.name = cfg.get("name", "Robofriend")
        self.base_prompt = cfg["base_prompt"].replace("{name}", self.name)
        self.mood_rules = cfg.get("mood_rules", "")
        self.mood_prompts = {}

        for mood in MOODS:
            entry = (cfg.get("moods") or {}).get(mood)
            if not entry or "prompt" not in entry:
                raise ValueError(f"{path}: moods.{mood}.prompt is missing")
            self.mood_prompts[mood] = entry["prompt"].replace("{name}", self.name)

        self.initial_mood = cfg.get("initial_mood", "neutral")

        if self.initial_mood not in MOODS:
            raise ValueError(f"{path}: initial_mood must be one of {MOODS}")

        triggers = cfg.get("mood_triggers") or {}
        self.kind_phrases = [str(p) for p in triggers.get("kind") or []]
        self.rude_phrases = [str(p) for p in triggers.get("rude") or []]

        self.drift_messages = int(cfg.get("mood_drift_messages", 0) or 0)

    def prompt(self):
        """Personality part of the system prompt for the current mood."""

        return "\n".join([
            self.base_prompt.strip(),
            "",
            self.mood_prompts[self.mood].strip(),
            "",
            self.mood_rules.strip(),
        ])

    # --------------------------------------------------------
    # Mood changes
    # --------------------------------------------------------

    def phrase_tone(self, text):
        """kind / rude / neutral from the phrase lists (None if both match)."""

        kind = contains_phrase(text, self.kind_phrases)
        rude = contains_phrase(text, self.rude_phrases)

        if kind and rude:
            return None                       # mixed ("please, you stupid can"): ask the model
        return "kind" if kind else "rude" if rude else "neutral"

    def judge(self, text, model_tone):
        """
        Combine the model's rating with the phrase lists:
        a phrase match counts when the model saw nothing special, but the
        model wins when it disagrees (e.g. "you are NOT stupid").
        """

        model_tone = model_tone if model_tone in TONES else "neutral"
        phrases = self.phrase_tone(text)

        if model_tone != "neutral" or phrases is None:
            return model_tone

        return phrases

    def _step(self, delta):

        index = max(0, min(len(MOODS) - 1, MOODS.index(self.mood) + delta))
        changed = MOODS[index] != self.mood
        self.mood = MOODS[index]
        return changed

    def apply_tone(self, tone):
        """
        kind -> one step better, rude -> one step worse. Neutral messages in
        a row slowly drift back to the initial mood. Returns True if changed.
        """

        if tone == "kind":
            self._neutral_count = 0
            return self._step(+1)

        if tone == "rude":
            self._neutral_count = 0
            return self._step(-1)

        self._neutral_count += 1

        if self.drift_messages and self._neutral_count >= self.drift_messages \
                and self.mood != self.initial_mood:
            self._neutral_count = 0
            home = MOODS.index(self.initial_mood)
            return self._step(1 if home > MOODS.index(self.mood) else -1)

        return False

    def set_mood(self, mood):
        """Set the mood directly. Returns True if it changed."""

        if mood not in MOODS or mood == self.mood:
            return False

        self.mood = mood
        self._neutral_count = 0
        return True

    def reset_mood(self):
        self._neutral_count = 0
        changed = self.mood != self.initial_mood
        self.mood = self.initial_mood
        return changed
