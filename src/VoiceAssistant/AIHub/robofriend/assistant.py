"""
The assistant: one user message in, one spoken reply out.

    speech/text -> (camera picture) -> Brain (LLM) -> mood + actions -> reply

Actions requested by the model (remember, forget, set_speaker, skill) are
carried out here. Replies go to the local speakers and/or remote devices.
Conversations with known persons are summarized into memory when the
speaker changes, after a pause, or on exit.

Observers (the GUI) can follow everything through the `events` callback:
    events(kind, data)   kind: user, robot, image, mood, action, state,
                         speaker, memory, system
"""

import gc
import os
import queue
import threading
import time

from . import settings as S
from .robot_skill import TARGET as ROBOT_TARGET
from .text_utils import contains_phrase, matches_pattern
from .remote_audio import EVERYWHERE, resample


# Placeholder names the model sometimes uses for an unknown speaker: never
# stored as a person.
GENERIC_NAMES = {"user", "visitor", "guest", "human", "person", "unknown", "someone",
                 "stranger", "friend", "you", "me", "besucher", "gast", "mensch", "nutzer",
                 "benutzer", "unbekannt", "jemand", "fremder"}


def _real_name(name):
    name = (name or "").strip()
    return name if name and name.lower() not in GENERIC_NAMES else None


class Assistant:

    def __init__(self, brain, personality, memory, skills, tts, stt=None, camera=None,
                 remote=None, mute=False, local_playback=S.REMOTE_LOCAL_PLAYBACK, robot=None,
                 robot_skill=None, pi=None):

        self.brain = brain
        self.personality = personality
        self.memory = memory
        self.skills = skills
        self.tts = tts
        self.stt = stt
        self.camera = camera
        self.remote = remote
        self.robot = robot                  # robot_link.RobotLink or None
        self.robot_skill = robot_skill      # robot_skill.RobotSkill or None: driving by voice
        self.pi = pi                        # robot_pi.RobotPi or None: face, ears, sounds, camera tilt
        self._obstacle_seq = robot.last_event_seq() if robot is not None else -1
        self._horn_time = 0.0
        brain.robot_skill = robot_skill
        if robot_skill is not None and skills is not None:
            robot_skill.start_doors(self._open_door)
        self.mute = mute
        self.local_playback = local_playback

        self.camera_enabled = camera is not None
        self.skills_enabled = skills is not None

        self.speaker = None                 # name of the person talking, if known
        self.speaker_log = []               # messages since this speaker started
        self.pending_summaries = []         # [(person, messages)] done after speaking
        self.last_activity = time.time()
        self.state = "idle"

        # One message at a time (input loops, remote devices and GUI).
        self.lock = threading.RLock()
        self.condense_lock = threading.Lock()   # one condensing job at a time

        # Observer callback: events(kind, data_dict). Set by the GUI.
        self.events = None

        if remote is not None:
            remote.mood = personality.mood

        if pi is not None:
            pi.show_mood(personality.mood)

    # --------------------------------------------------------
    # Events for observers (GUI)
    # --------------------------------------------------------

    def emit(self, kind, **data):

        if self.events is not None:
            try:
                self.events(kind, data)
            except Exception as error:  # noqa: BLE001
                print("[EVENT ERROR]", repr(error))

    def set_state(self, state):
        """idle / listening / processing / speaking"""

        if state != self.state:
            self.state = state
            self.emit("state", state=state)

    # --------------------------------------------------------
    # Controls (GUI)
    # --------------------------------------------------------

    def set_mood(self, mood):
        """Set the mood directly (not by the user's tone)."""

        old = self.personality.mood

        if self.personality.set_mood(mood):
            print(f"[MOOD] {old} -> {mood} (set by hand)")
            self._mood_changed(old, "manual")

    def set_speaker_manually(self, name):

        with self.lock:
            if name:
                self._set_speaker(name)
            elif self.speaker:
                if self.speaker_log:
                    self.pending_summaries.append((self.speaker, self.speaker_log))
                self.speaker, self.speaker_log = None, []
                self.emit("speaker", name=None)
                self._write_summaries()

    def set_camera_enabled(self, enabled):
        self.camera_enabled = bool(enabled) and self.camera is not None

    def set_skills_enabled(self, enabled):
        self.skills_enabled = bool(enabled) and self.skills is not None
        self.brain.skills = self.skills if self.skills_enabled else None

    def set_robot_skill_enabled(self, enabled):
        if self.robot_skill is not None:
            self.robot_skill.enabled = bool(enabled)

    def new_conversation(self):
        with self.lock:
            self.end_conversation("new conversation")

    # ---- memory maintenance ----

    def condense_entry(self, category, name):
        """
        Merge the facts of one entry with the language model (10-30 s).
        Runs without the conversation lock; facts added meanwhile are kept.
        Returns a status text.
        """

        with self.condense_lock:

            entry = self.memory.find(name, category)
            if entry is None:
                return "Entry not found."

            original = [dict(f) for f in entry["facts"]]
            # Important facts (moved to the top by the user) stay as they are.
            important = [f for f in original if f.get("important")]
            rest = [f for f in original if not f.get("important")]
            count = len(rest)
            if count < 2:
                return (f"Nothing to condense ({count} other facts"
                        + (f", {len(important)} important ones are kept as they are)."
                           if important else ")."))

            print(f"[MEMORY] Condensing {count} facts of {category} '{name}' in the background...")
            self.emit("action", text=f"Condensing the facts of '{name}'...")

            facts = self.brain.condense_facts({"category": category, "name": name,
                                               "facts": rest},
                                              known=[f["text"] for f in important])
            if not facts:
                self.emit("action", text=f"Facts of '{name}' kept as they are.")
                return "Nothing to merge - the facts were kept as they are."

            if not self.memory.replace_facts(category, name, important + facts, original):
                return "Entry not found."

        text = f"Facts of '{name}' condensed: {count} -> {len(facts)}."
        print(f"[MEMORY] {text} " + " | ".join(f["text"] for f in facts))
        self.emit("action", text=text)
        self.emit("memory")
        return text

    def condense_all(self):
        for entry in self.memory.snapshot():
            if len(entry["facts"]) >= 2:
                self.condense_entry(entry["category"], entry["name"])

    def add_photo(self, category, name, jpeg=None):
        """
        GUI: add a photo to an entry - the given JPEG, or (jpeg=None) a new
        picture from the camera. Returns a status text.
        """

        with self.lock:

            if self.memory.find(name, category) is None:
                return "Entry not found."

            if jpeg is None:
                if self.camera is None:
                    return "No camera available."
                print(f"[CAMERA] Taking a picture for '{name}'...")
                jpeg = self.camera.capture()
                if jpeg is None:
                    return "The camera did not deliver a picture."

            count = self.memory.add_image(category, name, jpeg)

        if count is None:
            return "Entry not found."

        self.emit("action", text=f"Photo added to '{name}' ({count} photos).")
        self.emit("memory")
        return None

    def purge_memory(self):
        """
        Forget everything: all memory entries and photos, the conversation
        history and the last camera snapshot. The open conversation is
        discarded, not summarized (it would end up in memory again).
        """

        with self.lock:

            self.pending_summaries = []
            self.speaker = None
            self.speaker_log = []
            self.brain.clear_history()

            entries, photos = self.memory.purge()

            if S.CAMERA_SAVE_SNAPSHOT and os.path.isfile(S.CAMERA_SAVE_SNAPSHOT):
                try:
                    os.remove(S.CAMERA_SAVE_SNAPSHOT)
                except OSError:
                    pass

            self._set_mood(None, reset=True)
            self.last_activity = time.time()

            self.emit("speaker", name=None)
            self.emit("system", text=f"Memory purged: {entries} entries and {photos} photos deleted, "
                                     "conversation history cleared.")
            self.emit("memory")

    # --------------------------------------------------------
    # Entry points (called from the input loops)
    # --------------------------------------------------------

    def handle_audio(self, audio, reply_to=None):
        """audio: float32 mono at S.SAMPLE_RATE."""

        with self.lock:
            self._handle_audio(audio, reply_to)

    def _handle_audio(self, audio, reply_to):

        self._begin()

        try:
            print("[Processing speech...]")

            result = self.stt.transcribe(audio) if self.stt else None

            if result:
                source = "microphone" if reply_to is None else self.remote.client_name(reply_to)
                self._respond(*result, reply_to=reply_to, source=source)

        except Exception as error:  # noqa: BLE001
            print("\n[ERROR] Processing failed:", repr(error))

        finally:
            self._end()

    def handle_text(self, text, lang, reply_to=None, source="text"):

        with self.lock:
            self._handle_text(text, lang, reply_to, source)

    def _handle_text(self, text, lang, reply_to, source):

        self._begin()

        try:
            self._respond(text, lang, reply_to=reply_to, source=source)
        except Exception as error:  # noqa: BLE001
            print("\n[ERROR] Processing failed:", repr(error))
        finally:
            self._end()

    def poll_remote(self, timeout=None):
        """
        Process one utterance from a remote device, if there is one.
        timeout=None: don't wait. Returns True if something was processed.
        """

        if self.remote is None:
            return False

        try:
            if timeout is None:
                audio, client = self.remote.recordings.get_nowait()
            else:
                audio, client = self.remote.recordings.get(timeout=timeout)
        except queue.Empty:
            return False

        print(f"\n[REMOTE] Speech from {self.remote.client_name(client)}")

        audio = resample(audio, S.REMOTE_SAMPLE_RATE, S.SAMPLE_RATE)
        self.handle_audio(audio, reply_to=client)

        return True

    def tick(self):
        """
        Call regularly while idle: says what the robot reports during a
        drive started by voice, and ends the conversation after a long pause.
        """

        if self.robot_skill is not None:
            for text, lang, reply_to in self.robot_skill.announcements():
                with self.lock:
                    self._begin()
                    try:
                        self.emit("action", text="Robot: " + text)
                        self.speak(text, lang, reply_to)
                    except Exception as error:  # noqa: BLE001
                        print("\n[ERROR] Robot announcement failed:", repr(error))
                    finally:
                        self._end()

        self._obstacle_horn()

        if (self.brain.history or self.speaker or self.personality.mood != self.personality.initial_mood) \
                and time.time() - self.last_activity > S.CONVERSATION_TIMEOUT_SECONDS:
            with self.lock:
                self.end_conversation("pause")

    def shutdown(self):

        if self.robot_skill is not None:
            self.robot_skill.close()
        if self.lock.acquire(timeout=30):
            try:
                self.end_conversation("exit")
            finally:
                self.lock.release()

    # --------------------------------------------------------
    # Conversation lifecycle
    # --------------------------------------------------------

    def end_conversation(self, reason):

        print(f"\n[CONVERSATION] Ended ({reason}).")
        self.emit("system", text=f"Conversation ended ({reason}).")

        if self.speaker and self.speaker_log:
            self.pending_summaries.append((self.speaker, self.speaker_log))

        self._write_summaries()

        self.speaker = None
        self.speaker_log = []
        self.emit("speaker", name=None)
        self.brain.clear_history()
        self._set_mood(None, reset=True)
        self.last_activity = time.time()

    def _set_speaker(self, name):

        name = _real_name(name)

        if not name or (self.speaker and name.lower() == self.speaker.lower()):
            return

        if self.speaker and self.speaker_log:
            # Someone else is talking now: summarize the previous person later.
            self.pending_summaries.append((self.speaker, self.speaker_log))
            self.speaker_log = []

        # If the speaker was unknown so far, the conversation up to now
        # belongs to the person who just introduced themselves.

        known = self.memory.find(name, "person") is not None
        entry = self.memory.touch(name)
        self.speaker = entry["name"]

        print(f"[SPEAKER] {self.speaker} ({'known' if known else 'new'})")
        self.emit("speaker", name=self.speaker, known=known)
        self.emit("memory")

    def _write_summaries(self):

        while self.pending_summaries:
            person, messages = self.pending_summaries.pop(0)
            summary = self.brain.summarize(person, messages)
            if summary:
                self.memory.add_conversation(person, summary)
                self.emit("action", text=f"Conversation with {person} saved to memory.")
                self.emit("memory")

    def _set_mood(self, tone, reset=False):

        old = self.personality.mood
        changed = self.personality.reset_mood() if reset else self.personality.apply_tone(tone)

        if changed:
            print(f"[MOOD] {old} -> {self.personality.mood}")
            self._mood_changed(old, "reset" if reset else tone)

    def _mood_changed(self, old, reason):

        if self.remote is not None:
            self.remote.broadcast_mood(self.personality.mood)

        if self.pi is not None:
            self.pi.show_mood(self.personality.mood)
            if reason == "manual":                       # set in the window: the robot reacts too
                self._mood_sound({"happy": "kind", "grumpy": "rude"}.get(self.personality.mood))

        self.emit("mood", old=old, mood=self.personality.mood, reason=reason)

    # --------------------------------------------------------
    # The real robot (Raspberry Pi): sounds and camera tilt
    # --------------------------------------------------------

    def _mood_sound(self, tone):
        """Giggle at a kind message while happy, burp or fart at a rude one while grumpy."""

        if self.pi is None:
            return
        mood = self.personality.mood
        if mood == "happy" and tone == "kind":
            self.pi.play_event("happy")
        elif mood == "grumpy" and tone == "rude":
            self.pi.play_event("grumpy")

    def _open_door(self, opener):
        """
        The robot waits in front of a door with an opener (robot_skill.py, from
        its own thread): the command "open" of this device in skills.yaml. It is
        part of a drive the robot agreed to, so its mood does not matter here.
        """

        if not self.skills_enabled:
            return False

        result = self.skills.execute(opener, "open")
        self.emit("action", text=f"Door opener {opener}: " + ("OK" if result.ok else result.detail))

        return result.ok

    def _obstacle_horn(self):
        """
        Horn when the PathFollower stops in front of an obstacle (its events).
        Not at a closed door: there it asks for help (robot_skill.py).
        """

        if self.robot is None:
            return
        events = self.robot.events_after(self._obstacle_seq)
        if not events:
            return
        self._obstacle_seq = events[-1][0]
        if self.pi is None:
            return
        for _, data, _ in events:
            if data is None:
                continue
            event = str(data.get("event", ""))
            if (event == "waiting" or event.endswith("_blocked")) and data.get("reason") not in ("cliff", "door") \
                    and time.monotonic() - self._horn_time > S.ROBOT_PI_OBSTACLE_SOUND_SECONDS:
                self._horn_time = time.monotonic()
                self.pi.play_event("obstacle")

    def look(self, direction):
        """
        Tilt the robot's camera: direction "up" or "down".
        Returns (moved, note for the language model about what happened).
        """

        if self.pi is None or not self.pi.online:
            return False, f"(System note: the user asked you to look {direction}, but your camera head " \
                   "is not connected, so you could not move it. Say so briefly.)"

        step = abs(S.ROBOT_PI_TILT_STEP) * (1 if direction == "up" else -1)
        sent, old, new = self.pi.tilt(step)
        if not sent:
            return False, f"(System note: you could not tilt your camera {direction}, the robot did not take " \
                   "the command.)"
        if old is not None and old == new:
            print(f"[ROBOT PI] Camera already all the way {direction}.")
            self.emit("action", text=f"Camera already all the way {direction}")
            return False, f"(System note: the user asked you to look {direction}, but your camera is already " \
                   f"tilted all the way {direction}. Say so briefly.)"
        print(f"[ROBOT PI] Camera tilted {direction}: {old} -> {new}")
        self.emit("action", text=f"Camera tilted {direction}")
        return True, f"(System note: you have just tilted your camera {direction}, as the user asked. " \
               "Confirm it briefly.)"

    # --------------------------------------------------------
    # One message
    # --------------------------------------------------------

    def _begin(self):

        self.set_state("processing")

        if self.remote is not None:
            self.remote.busy.set()            # remote devices get "busy" now
            self.remote.broadcast_state("processing")

    def _end(self):

        self.last_activity = time.time()
        self.set_state("idle")

        if self.remote is not None:
            self.remote.busy.clear()
            self.remote.broadcast_state("idle")

        gc.collect()

    def _respond(self, text, lang, reply_to=None, source="text"):

        if time.time() - self.last_activity > S.CONVERSATION_TIMEOUT_SECONDS and self.brain.history:
            self.end_conversation("pause")

        self.last_activity = time.time()
        if self.robot_skill is not None:
            self.robot_skill.lang = lang                # for what it says by itself
        self.emit("user", text=text, lang=lang, source=source, speaker=self.speaker)

        # ---- camera tilt ("look up", "look down") --------------------
        moved, note = False, None
        if self.pi is not None:
            if matches_pattern(text, S.ROBOT_LOOK_UP_PATTERNS):
                moved, note = self.look("up")
            elif matches_pattern(text, S.ROBOT_LOOK_DOWN_PATTERNS):
                moved, note = self.look("down")
            if moved and self.camera_enabled:
                time.sleep(0.8)                         # a picture asked for now must show the new view

        # ---- camera -------------------------------------------------
        look = (contains_phrase(text, S.CAMERA_TRIGGERS)
                or matches_pattern(text, S.CAMERA_TRIGGER_PATTERNS))
        recognize = contains_phrase(text, S.RECOGNITION_TRIGGERS)
        memorize = contains_phrase(text, S.CAMERA_MEMORY_TRIGGERS)

        image = None
        reference_photos = None

        if self.camera_enabled and (look or recognize or memorize):

            print("\n[CAMERA] Taking a picture...")
            image = self.camera.capture()

            if image is not None:
                self.emit("image", jpeg=image)

            if image is None and look:
                self.speak(S.CAMERA_ERROR_MESSAGES.get(lang, S.CAMERA_ERROR_MESSAGES["en"]),
                           lang, reply_to)
                return

            if image is not None and recognize and S.MEMORY_MAX_REFERENCE_PHOTOS > 0:
                reference_photos = self.memory.reference_photos(S.MEMORY_MAX_REFERENCE_PHOTOS)

        # ---- language model -----------------------------------------
        print("\n[Thinking...]")

        answer = self.brain.ask(text, lang, self.speaker, image, reference_photos, note=note)

        if answer is None:
            return

        # Mood first: a polite request can cheer the robot up enough to help.
        tone = self.personality.judge(text, answer.tone)
        print(f"[MOOD] user was {tone} (model: {answer.tone}, "
              f"phrases: {self.personality.phrase_tone(text) or 'mixed'})")
        self.emit("tone", tone=tone)
        self._set_mood(tone)
        self._mood_sound(tone)

        # ---- actions ------------------------------------------------
        results = self._run_actions(answer.actions, image, memorize, lang, reply_to)

        reply = answer.reply

        if results:
            reply = self.brain.follow_up(results, lang) or reply

        if not reply:
            print("[OLLAMA] Empty reply.")
            return

        self.brain.add_exchange(text, reply, had_image=image is not None)
        self.speaker_log += self.brain.history[-2:]

        self.speak(reply, lang, reply_to)

        # Slow memory work after speaking, so the reply is not delayed.
        self._write_summaries()

    def _run_actions(self, actions, image, memorize, lang="en", reply_to=None):
        """Carry out the model's actions. Returns results the model must see."""

        results = []
        image_saved = False

        for action in actions:

            kind = action.get("type")

            try:

                if kind == "remember":

                    category = action.get("category", "note")
                    name = action.get("name")
                    if category == "person":
                        name = _real_name(name) or self.speaker
                        if not name:
                            print("[MEMORY] Person without a name - not stored.")
                            results.append("remember: NOT stored, you do not know the user's name. "
                                           "Ask for the name first.")
                            continue
                    store_image = (image is not None and not image_saved
                                   and (action.get("save_image") or memorize))

                    if not name and not action.get("fact"):
                        continue

                    self.memory.remember(category, name or "note", action.get("fact"),
                                         image if store_image else None)
                    image_saved = image_saved or store_image
                    self.emit("action", text=f"Remembered {category} '{name or 'note'}': "
                                             f"{action.get('fact') or ''}"
                                             + (" (with photo)" if store_image else ""))
                    self.emit("memory")

                elif kind == "forget":

                    if self.memory.forget(action.get("category"), action.get("name") or ""):
                        self.emit("action", text=f"Forgot '{action.get('name')}'.")
                        self.emit("memory")
                    else:
                        results.append(f"forget {action.get('name')}: nothing stored under this name")

                elif kind == "set_speaker":

                    self._set_speaker(action.get("name"))

                elif kind == "skill" and action.get("target") == ROBOT_TARGET:

                    if self.robot_skill is None or not self.robot_skill.enabled:
                        continue

                    result = self.robot_skill.execute(action.get("command"), action.get("location"),
                                                      mood=self.personality.mood, lang=lang, reply_to=reply_to,
                                                      facing=action.get("facing"))
                    place = action.get("location") if result.command in ("go_to", "set_position") else None
                    self.emit("action", text=f"robot {result.command}" + (f" {place}" if place else "")
                                             + (": OK" if result.ok and not result.report else f": {result.detail}"))
                    if result.report:
                        results.append(f"robot {result.command}: {result.detail}")

                elif kind == "skill":

                    if not self.skills_enabled:
                        continue

                    result = self.skills.execute(action.get("target"), action.get("command"),
                                                 action.get("value"), mood=self.personality.mood)
                    value = action.get("value")
                    self.emit("action", text=f"{result.target} {result.command}"
                                             + (f" {value}" if value is not None else "")
                                             + (": OK" if result.ok else f": {result.detail}"))
                    if result.report:
                        state = "OK" if result.ok else "FAILED"
                        results.append(f"{result.target} {result.command}: {state}, {result.detail}")

            except Exception as error:  # noqa: BLE001
                print(f"[ACTION ERROR] {action}: {error!r}")

        return results

    # --------------------------------------------------------
    # Speech output
    # --------------------------------------------------------

    def speak(self, text, lang, reply_to=None):
        """
        reply_to: the remote device that asked (None = local input), or
        EVERYWHERE (all remote devices and the local speakers).
        The reply goes to that device, to all remote listeners, and to the
        local speakers as configured (REMOTE_LOCAL_PLAYBACK, --mute).
        """

        print(f"\n[{self.personality.name.upper()} | {self.personality.mood}]")
        print(text)
        self.emit("robot", text=text, mood=self.personality.mood, lang=lang)

        targets = self.remote.output_targets(reply_to) if self.remote is not None else []

        local = not self.mute and (
            self.remote is None
            or self.local_playback == "always"
            or (self.local_playback == "local_input" and reply_to in (None, EVERYWHERE)))

        if not targets and not local:
            return

        remote_done = None

        try:

            audio, sample_rate = self.tts.synthesize(text, lang)
            self.set_state("speaking")

            if targets:
                self.remote.broadcast_state("speaking")
                remote_done = self.remote.send_audio(audio, sample_rate, targets)
                print("[REMOTE] Sending reply to:",
                      ", ".join(self.remote.client_name(t) for t in targets))

            if local:
                import sounddevice as sd
                try:
                    sd.play(audio.reshape(-1, 1), samplerate=sample_rate, blocking=True)
                finally:
                    sd.stop()

            # Wait until the remote devices have played the reply too.
            if remote_done is not None:
                remote_done.result(timeout=len(audio) / sample_rate + 15)

        except Exception as error:  # noqa: BLE001
            print("[TTS error]", repr(error))
