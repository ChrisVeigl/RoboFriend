"""
Long-term memory of the robot.

Entries (persons, places, objects, notes) are stored in memory/memory.json,
photos in memory/images/. Each entry collects facts over time; persons also
get short summaries of the conversations held with them.

    {
      "category": "person", "name": "Anna",
      "facts": [{"text": "loves green tea", "date": "2026-12-05 14:10"}],
      "conversations": [{"date": "...", "summary": "..."}],
      "images": [{"file": "images/person_anna_20261205-141012.jpg", "date": "..."}],
      "created": "...", "updated": "..."
    }
"""

import json
import os
import re
import threading
import time

CATEGORIES = ("person", "place", "object", "note")


def _now():
    return time.strftime("%Y-%m-%d %H:%M")


def _important_first(facts):
    """Important facts (moved to the top by the user) first, order kept otherwise."""
    return ([f for f in facts if f.get("important")]
            + [f for f in facts if not f.get("important")])


def _prompt_facts(facts, limit):
    """
    The facts sent to the model: all important ones first (in their order),
    then the newest of the others, at most limit (important ones always).
    """
    top = [f for f in facts if f.get("important")]
    rest = [f for f in facts if not f.get("important")]
    room = max(0, limit - len(top))
    return top + (rest[-room:] if room else [])


def _slug(text):
    return re.sub(r"[^a-z0-9]+", "_", text.lower()).strip("_")[:40] or "entry"


class MemoryStore:

    def __init__(self, directory):

        self.directory = directory
        self.image_dir = os.path.join(directory, "images")
        self.file = os.path.join(directory, "memory.json")
        self._lock = threading.Lock()
        self.entries = []

        if os.path.isfile(self.file):
            with open(self.file, encoding="utf-8") as f:
                self.entries = json.load(f).get("entries", [])

        print(f"[MEMORY] {len(self.entries)} entries loaded from {self.file}")

    # --------------------------------------------------------
    # Storage
    # --------------------------------------------------------

    def save(self):

        os.makedirs(self.directory, exist_ok=True)
        tmp = self.file + ".tmp"

        with open(tmp, "w", encoding="utf-8") as f:
            json.dump({"entries": self.entries}, f, ensure_ascii=False, indent=2)

        os.replace(tmp, self.file)

    def find(self, name, category=None):

        key = name.strip().lower()

        for entry in self.entries:
            if entry["name"].lower() == key and (category is None or entry["category"] == category):
                return entry

        return None

    def _get_or_create(self, category, name):

        entry = self.find(name, category)

        if entry is None:
            entry = {
                "category": category, "name": name.strip(),
                "facts": [], "conversations": [], "images": [],
                "created": _now(), "updated": _now(),
            }
            self.entries.append(entry)

        return entry

    # --------------------------------------------------------
    # Changes (called for the model's actions)
    # --------------------------------------------------------

    def remember(self, category, name, fact=None, image=None):
        """Add a fact and/or a JPEG photo to an entry. Returns the entry."""

        if category not in CATEGORIES:
            category = "note"

        name = (name or "").strip() or "note"

        with self._lock:

            entry = self._get_or_create(category, name)

            if fact and fact.strip() and fact.strip() not in [f["text"] for f in entry["facts"]]:
                entry["facts"].append({"text": fact.strip(), "date": _now()})

            if image:
                self._store_image(entry, image)

            entry["updated"] = _now()
            self.save()

        print(f"[MEMORY] {category} '{name}': " + (fact or "") + (" [+photo]" if image else ""))

        return entry

    def _store_image(self, entry, image):
        """Write a JPEG into images/ (unique file name) and add it to the entry."""

        os.makedirs(self.image_dir, exist_ok=True)

        base = f"{entry['category']}_{_slug(entry['name'])}_{time.strftime('%Y%m%d-%H%M%S')}"
        filename, counter = f"{base}.jpg", 2
        while os.path.exists(os.path.join(self.image_dir, filename)):
            filename, counter = f"{base}_{counter}.jpg", counter + 1

        with open(os.path.join(self.image_dir, filename), "wb") as f:
            f.write(image)

        entry["images"].append({"file": f"images/{filename}", "date": _now()})

    def _delete_file(self, item):
        try:
            os.remove(self.image_path(item))
        except OSError:
            pass

    def add_image(self, category, name, image):
        """Add one more JPEG photo to an existing entry. Returns the number of photos."""

        with self._lock:
            entry = self.find(name, category)
            if entry is None:
                return None
            self._store_image(entry, image)
            entry["updated"] = _now()
            self.save()
            count = len(entry["images"])

        print(f"[MEMORY] Photo added to {category} '{name}' ({count} photos)")
        return count

    def forget(self, category, name):

        with self._lock:

            # The model does not always pick the category used when storing
            # ("keys": object or place?), so fall back to any category.
            entry = (self.find(name, category) if category in CATEGORIES else None) \
                or self.find(name)

            if entry is None:
                return False

            self.entries.remove(entry)
            self.save()

            for item in entry["images"]:
                self._delete_file(item)

        print(f"[MEMORY] Forgot {entry['category']} '{entry['name']}' "
              f"and deleted {len(entry['images'])} photo(s)")

        return True

    def purge(self):
        """Delete ALL entries and all photos in the images folder. Returns (entries, photos)."""

        with self._lock:

            count = len(self.entries)
            self.entries = []
            self.save()

            photos = 0
            if os.path.isdir(self.image_dir):
                for filename in os.listdir(self.image_dir):
                    path = os.path.join(self.image_dir, filename)
                    if os.path.isfile(path):
                        try:
                            os.remove(path)
                            photos += 1
                        except OSError as error:
                            print(f"[MEMORY] Cannot delete {path}: {error}")

        print(f"[MEMORY] Purged: {count} entries and {photos} photos deleted.")

        return count, photos

    # --------------------------------------------------------
    # Editing (GUI)
    # --------------------------------------------------------

    def snapshot(self):
        """Deep copy of all entries, safe to read in another thread."""

        with self._lock:
            return json.loads(json.dumps(self.entries))

    def _edit(self, category, name, func):

        with self._lock:
            entry = self.find(name, category)
            if entry is None:
                return False
            func(entry)
            entry["updated"] = _now()
            self.save()
            return True

    def delete_item(self, category, name, field, index):
        """Delete facts[index], conversations[index] or images[index] of an entry."""

        def func(entry):
            item = entry[field].pop(index)
            if field == "images":
                self._delete_file(item)
                print(f"[MEMORY] Photo deleted from '{name}': {item['file']}")

        return self._edit(category, name, func)

    def edit_text(self, category, name, field, index, text):
        """Correct the text of facts[index] or conversations[index] (the date is kept)."""

        text = text.strip()
        if not text:
            return False

        key = "text" if field == "facts" else "summary"
        return self._edit(category, name, lambda entry: entry[field][index].update({key: text}))

    def _backup(self):
        """Copy memory.json to memory.json.bak (before condensing or merging)."""

        if os.path.isfile(self.file):
            with open(self.file, "rb") as src, open(self.file + ".bak", "wb") as dst:
                dst.write(src.read())

    def merge(self, keys, target):
        """
        Merge several entries into one. keys: [(category, name)], target:
        the one that keeps its name and category; it gets all facts
        (without duplicates), conversations and photos of the others, which
        are removed. Returns the merged entry or None.
        """

        with self._lock:

            main = self.find(target[1], target[0])
            others = [self.find(name, category) for category, name in keys]
            others = [e for e in others if e is not None and e is not main]

            if main is None or not others:
                return None

            self._backup()

            for other in others:

                texts = {f["text"].strip().lower() for f in main["facts"]}
                for fact in other["facts"]:
                    if fact["text"].strip().lower() not in texts:
                        main["facts"].append(fact)
                        texts.add(fact["text"].strip().lower())

                main["conversations"] = main.get("conversations", []) + other.get("conversations", [])
                main["images"] += other["images"]
                main["created"] = min(main["created"], other["created"])
                if other.get("last_seen"):
                    main["last_seen"] = max(main.get("last_seen") or "", other["last_seen"])

                self.entries.remove(other)

            # Facts keep their order (important ones first), the rest by date.
            main["facts"] = _important_first(main["facts"])
            for field in ("conversations", "images"):
                main[field].sort(key=lambda item: item.get("date", ""))

            main["updated"] = _now()
            self.save()

        print(f"[MEMORY] Merged into {main['category']} '{main['name']}': "
              + ", ".join(f"{e['category']} '{e['name']}'" for e in others))
        return main

    def replace_facts(self, category, name, facts, original=None):
        """
        Replace the facts of an entry (after condensing). original = the
        facts the condensing started from: facts added since then are kept.
        A backup of the whole memory is written to memory.json.bak first.
        """

        with self._lock:

            entry = self.find(name, category)
            if entry is None:
                return False

            self._backup()

            if original is not None:
                facts = facts + [f for f in entry["facts"] if f not in original]

            entry["facts"] = _important_first(facts)
            entry["updated"] = _now()
            self.save()

        return True

    def set_important(self, category, name, index, important=True):
        """
        important=True: mark facts[index] as important and move it to the top
        (it is always sent to the model, before the other facts).
        False: back to a normal fact, sorted in by date below the important ones.
        """

        def func(entry):
            fact = entry["facts"].pop(index)
            if important:
                fact["important"] = True
                entry["facts"].insert(0, fact)
            else:
                fact.pop("important", None)
                entry["facts"].append(fact)
                top = [f for f in entry["facts"] if f.get("important")]
                rest = sorted((f for f in entry["facts"] if not f.get("important")),
                              key=lambda f: f["date"])
                entry["facts"] = top + rest

        return self._edit(category, name, func)

    def rename(self, category, name, new_name):

        new_name = new_name.strip()
        if not new_name or self.find(new_name, category) is not None:
            return False

        return self._edit(category, name, lambda e: e.update(name=new_name))

    def image_path(self, item):
        return os.path.join(self.directory, item["file"])

    def add_conversation(self, person, summary):

        if not summary:
            return

        with self._lock:
            entry = self._get_or_create("person", person)
            entry["conversations"].append({"date": _now(), "summary": summary.strip()})
            entry["updated"] = _now()
            self.save()

        print(f"[MEMORY] Conversation with {person} summarized: {summary}")

    def touch(self, person):
        """Remember that a person has been met (creates the entry if needed)."""

        with self._lock:
            entry = self._get_or_create("person", person)
            entry["last_seen"] = _now()
            self.save()

        return entry

    # --------------------------------------------------------
    # Context for the language model
    # --------------------------------------------------------

    def _mentioned(self, entry, text):
        return re.search(r"\b" + re.escape(entry["name"].lower()), text.lower()) is not None

    @staticmethod
    def _details(entry):

        lines = [f'{entry["category"].upper()} "{entry["name"]}"'
                 + (" (photo stored)" if entry["images"] else "") + ":"]

        for fact in _prompt_facts(entry["facts"], 10):
            lines.append(f"  - {fact['text']} ({fact['date'][:10]})"
                         + (" [important]" if fact.get("important") else ""))

        for conv in entry.get("conversations", [])[-3:]:
            lines.append(f"  - conversation on {conv['date'][:10]}: {conv['summary']}")

        return "\n".join(lines)

    def context(self, user_text, speaker, max_chars=2500):
        """
        Memory section for the system prompt: full details for the current
        speaker and for entries mentioned in the question, plus a short
        index of everything else (most recently updated first).
        """

        if not self.entries:
            return "MEMORY: You do not remember anything yet."

        ordered = sorted(self.entries, key=lambda e: e["updated"], reverse=True)

        detailed = [e for e in ordered
                    if (speaker and e["category"] == "person" and e["name"].lower() == speaker.lower())
                    or self._mentioned(e, user_text)]

        parts = ["MEMORY (what you really remember):"]
        size = 0

        for entry in detailed:
            block = self._details(entry)
            if size + len(block) > max_chars:
                break
            parts.append(block)
            size += len(block)

        others = [e for e in ordered if e not in detailed]

        if others:
            parts.append("Other memories (short):")

            for entry in others:
                facts = "; ".join(f["text"] for f in _prompt_facts(entry["facts"], 2))
                if entry.get("conversations"):
                    facts = (facts + "; " if facts else "") + "talked on " + entry["conversations"][-1]["date"][:10]
                line = f'- {entry["category"]} "{entry["name"]}": {facts}'[:160]
                if size + len(line) > max_chars:
                    parts.append(f"- ... and {len(others)} more")
                    break
                parts.append(line)
                size += len(line)

        return "\n".join(parts)

    def reference_photos(self, max_count):
        """Latest photo of up to max_count persons: [(name, jpeg_bytes)]."""

        persons = [e for e in self.entries if e["category"] == "person" and e["images"]]
        persons.sort(key=lambda e: e.get("last_seen", e["updated"]), reverse=True)

        photos = []

        for entry in persons[:max_count]:
            path = os.path.join(self.directory, entry["images"][-1]["file"])
            try:
                with open(path, "rb") as f:
                    photos.append((entry["name"], f.read()))
            except OSError:
                pass

        return photos
