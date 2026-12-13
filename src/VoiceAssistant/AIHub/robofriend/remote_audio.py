"""
Remote audio devices for the Robofriend voice assistant.

A small WebSocket server (one background thread with its own asyncio loop)
that lets devices in the same network talk to the assistant:

  * "ptt" clients (e.g. the ESP32-S3-BOX) record speech while a button is
    held and receive the spoken reply to their own questions.
  * "listener" clients (e.g. a Raspberry Pi with a speaker) only receive
    audio: every reply the assistant speaks, whoever asked.
  * a "robot" client (the PathFollower) reports its position and takes
    commands. Its messages are handled by robot_link.RobotLink; it gets
    no audio, state or mood messages.

Protocol (one WebSocket connection per device, default port 8765)
----------------------------------------------------------------
All control messages are JSON text frames, audio is sent in binary frames
as raw PCM: signed 16 bit little endian, mono, REMOTE_SAMPLE_RATE Hz
(16000 by default) in both directions.

client -> server
  {"type": "hello", "role": "ptt" | "listener" | "robot", "name": "...",
   "token": "..."}
  {"type": "start"}                    begin of an utterance (ptt only)
  <binary PCM frames>                  microphone audio (ptt only)
  {"type": "stop"}                     end of the utterance (ptt only)
  {"type": "view", "screen": "camera" | "map" | "none", "w": 320, "h": 240}
                                       what the device's screen shows: pictures
                                       of the robot camera or of the map around
                                       the robot are sent while it is not "none"
                                       (box_view.py)
  {"type": "view_ack"}                 the last picture is shown: send the next

server -> client
  {"type": "welcome", "sample_rate": 16000, "channels": 1, "format": "s16le",
   "mood": "grumpy"}
  {"type": "state", "state": "idle" | "processing" | "speaking"}
  {"type": "mood", "mood": "grumpy" | "neutral" | "happy"}
                                       robot mood changed (eyes of the device)
  {"type": "busy"}                     utterance rejected, assistant busy
  {"type": "error", "message": "..."}
  {"type": "audio_start", "sample_rate": 16000, "channels": 1,
   "format": "s16le", "bytes": N}
  <binary PCM frames>                  reply audio, paced at about real time
  {"type": "audio_end"}
  {"type": "frame", "screen": "camera" | "map", "bytes": N, "w": W, "h": H}
  <binary frames>                      a JPEG of N bytes in pieces of at most
                                       8 KB, nothing else in between
  {"type": "view_info", "screen": "...", "text": "..."}
                                       why there is no picture ("" = fine)
"""

import asyncio
import json
import queue
import socket
import threading
from math import gcd

import numpy as np
from scipy import signal


def resample(audio, from_rate, to_rate):
    """Resample a float32 mono signal (no-op if the rates are equal)."""

    if from_rate == to_rate or len(audio) == 0:
        return audio.astype(np.float32, copy=False)

    g = gcd(int(from_rate), int(to_rate))

    return signal.resample_poly(
        audio, int(to_rate) // g, int(from_rate) // g
    ).astype(np.float32)


def float_to_pcm16(audio):

    audio = np.clip(audio, -1.0, 1.0)

    return (audio * 32767.0).astype("<i2").tobytes()


def local_ip_addresses():
    """IPv4 addresses of this computer (for the startup message only)."""

    try:
        _, _, addresses = socket.gethostbyname_ex(socket.gethostname())
    except OSError:
        return []

    return [a for a in addresses if not a.startswith("127.")]


# speak(..., reply_to=EVERYWHERE): on all devices and the local speakers (a call for help)
EVERYWHERE = "everywhere"


class RemoteAudioServer:

    def __init__(
        self,
        host="0.0.0.0",
        port=8765,
        sample_rate=16000,
        token=None,
        max_recording_seconds=30,
        min_recording_seconds=0.4,
        chunk_ms=40,
        lead_seconds=0.4,
        accept_audio=True,
        stall_seconds=6,
    ):

        self.host = host
        self.port = port
        self.sample_rate = sample_rate
        self.token = token
        self.max_recording_bytes = int(max_recording_seconds * sample_rate) * 2
        self.min_recording_bytes = int(min_recording_seconds * sample_rate) * 2
        self.chunk_bytes = int(sample_rate * chunk_ms / 1000) * 2
        self.lead_seconds = lead_seconds

        # A recording that gets no audio for this long is given up (the
        # device hangs or its connection is stuck). 0 = wait forever.
        self.stall_seconds = stall_seconds

        # False = only the robot may connect (started without --remote).
        self.accept_audio = accept_audio

        # robot_link.RobotLink, set by it; receives the robot's messages.
        self.robot = None

        # box_view.DeviceViews, set by it; sends camera / map pictures.
        self.views = None

        # Finished utterances: (float32 audio at sample_rate, client)
        self.recordings = queue.Queue(maxsize=2)

        # Set by the assistant while it processes or speaks.
        self.busy = threading.Event()

        # Current robot mood, sent to devices on connect and on change.
        self.mood = "neutral"

        self._clients = {}           # websocket -> info dict
        self._loop = None
        self._error = None

    # --------------------------------------------------------
    # Start-up (called from the main thread)
    # --------------------------------------------------------

    def start(self):

        ready = threading.Event()

        thread = threading.Thread(
            target=self._thread_main, args=(ready,),
            name="remote-audio", daemon=True
        )
        thread.start()

        if not ready.wait(10):
            raise RuntimeError("Remote audio server did not start.")

        if self._error:
            raise RuntimeError(
                f"Remote audio server could not listen on port "
                f"{self.port}: {self._error}"
            )

    def _thread_main(self, ready):

        try:
            asyncio.run(self._serve(ready))
        except Exception as error:  # noqa: BLE001
            self._error = error
            ready.set()

    async def _serve(self, ready):

        from websockets.asyncio.server import serve

        self._loop = asyncio.get_running_loop()

        async with serve(
            self._handler, self.host, self.port,
            max_size=2 ** 20,
            ping_interval=20,
            ping_timeout=20,
        ):
            ready.set()
            await self._watch_recordings()   # runs forever

    # --------------------------------------------------------
    # Thread-safe API for the assistant (main thread)
    # --------------------------------------------------------

    def client_name(self, client):

        info = self._clients.get(client)

        return info["name"] if info else "disconnected device"

    def clients(self):
        """[(name, role)] of the connected devices."""

        return [(info["name"], info["role"]) for info in list(self._clients.values())]

    def send_to(self, client, message):
        """Send one text (str) or binary (bytes) frame to a client."""

        if self._loop is None or client not in self._clients:
            return False

        asyncio.run_coroutine_threadsafe(
            self._send(client, message), self._loop
        )

        return True

    def send_frame(self, client, header, data, piece_bytes=8192):
        """
        Send a JSON header and then data in binary pieces, with nothing
        else in between (devices take binary frames as audio otherwise).
        Returns a concurrent.futures.Future (True = sent) or None.
        """

        if self._loop is None or client not in self._clients:
            return None

        messages = [json.dumps(header, separators=(",", ":"))]
        messages += [bytes(data[i:i + piece_bytes]) for i in range(0, len(data), piece_bytes)]

        return asyncio.run_coroutine_threadsafe(self._send(client, *messages), self._loop)

    def output_targets(self, reply_to=None):
        """
        Clients that should hear a reply: all listeners + the asker.
        reply_to = EVERYWHERE: all push-to-talk devices too.
        """

        targets = [
            ws for ws, info in list(self._clients.items())
            if info["role"] == "listener" or (reply_to == EVERYWHERE and info["role"] == "ptt")
        ]

        if reply_to is not None and reply_to in self._clients \
                and reply_to not in targets:
            targets.append(reply_to)

        return targets

    def broadcast_state(self, state):
        """Tell every connected device what the assistant is doing."""

        if self._loop is None:
            return

        message = json.dumps({"type": "state", "state": state})

        asyncio.run_coroutine_threadsafe(
            self._broadcast(message), self._loop
        )

    def broadcast_mood(self, mood):
        """Tell every connected device the robot's new mood."""

        self.mood = mood

        if self._loop is None:
            return

        message = json.dumps({"type": "mood", "mood": mood})

        asyncio.run_coroutine_threadsafe(
            self._broadcast(message), self._loop
        )

    def send_audio(self, audio, sample_rate, targets):
        """
        Stream float32 mono audio to the given clients.
        Returns a concurrent.futures.Future that completes when the audio
        should have finished playing on the devices, or None.
        """

        if self._loop is None or not targets:
            return None

        pcm = float_to_pcm16(resample(audio, sample_rate, self.sample_rate))

        return asyncio.run_coroutine_threadsafe(
            self._stream_audio(pcm, list(targets)), self._loop
        )

    # --------------------------------------------------------
    # asyncio side
    # --------------------------------------------------------

    async def _send(self, ws, *messages):
        """
        Send one or more messages without raising; returns False if the
        client is gone. Several messages go out together (one lock per
        client), so a picture is never cut by reply audio.
        """

        info = self._clients.get(ws)
        lock = info.get("send_lock") if info else None

        try:
            if lock is None:
                for message in messages:
                    await ws.send(message)
            else:
                async with lock:
                    for message in messages:
                        await ws.send(message)
            return True
        except Exception:  # noqa: BLE001  (ConnectionClosed and friends)
            return False

    async def _broadcast(self, message):

        # The robot has no display or speaker for assistant state and mood.
        clients = [ws for ws, info in list(self._clients.items())
                   if info["role"] != "robot"]

        await asyncio.gather(*(self._send(ws, message) for ws in clients))

    async def _stream_audio(self, pcm, targets):

        loop = asyncio.get_running_loop()
        bytes_per_second = self.sample_rate * 2

        header = json.dumps({
            "type": "audio_start",
            "sample_rate": self.sample_rate,
            "channels": 1,
            "format": "s16le",
            "bytes": len(pcm),
        })

        alive = [ws for ws in targets if await self._send(ws, header)]

        start = loop.time()

        for offset in range(0, len(pcm), self.chunk_bytes):

            if not alive:
                break

            # Stay at most lead_seconds ahead of real time, so devices
            # need only a small buffer and listeners stay in sync.
            ahead = offset / bytes_per_second - (loop.time() - start)

            if ahead > self.lead_seconds:
                await asyncio.sleep(ahead - self.lead_seconds)

            chunk = pcm[offset:offset + self.chunk_bytes]

            alive = [ws for ws in alive if await self._send(ws, chunk)]

        end = json.dumps({"type": "audio_end"})

        for ws in alive:
            await self._send(ws, end)

        # Return only when the devices have (roughly) played everything.
        remaining = len(pcm) / bytes_per_second - (loop.time() - start)

        if remaining > 0:
            await asyncio.sleep(remaining)

    async def _watch_recordings(self):
        """Give up recordings whose device stopped sending (see stall_seconds)."""

        loop = asyncio.get_running_loop()

        while True:

            await asyncio.sleep(1)

            if not self.stall_seconds:
                continue

            for ws, info in list(self._clients.items()):

                if info["recording"] is None or \
                        loop.time() - info["last_audio"] < self.stall_seconds:
                    continue

                info["recording"] = None

                print(f"[REMOTE] Recording from {info['name']} given up: "
                      f"no audio for {self.stall_seconds} s (slow or lost connection).")

                await self._send(ws, json.dumps({"type": "state", "state": self._state()}))

    def _state(self):
        return "processing" if self.busy.is_set() else "idle"

    async def _handler(self, ws):

        loop = asyncio.get_running_loop()

        info = {
            "role": None,
            "name": "%s:%s" % ws.remote_address[:2],
            "recording": None,
            "last_audio": 0.0,       # loop time of the last "start" or audio frame
            "send_lock": asyncio.Lock(),
        }

        try:

            async for message in ws:

                # ---- binary frames: robot data or microphone audio -----
                if isinstance(message, bytes):

                    if info["role"] == "robot":
                        if ws in self._clients and self.robot is not None:
                            self.robot.on_binary(ws, message)
                        continue

                    rec = info["recording"]
                    info["last_audio"] = loop.time()

                    if rec is not None and \
                            len(rec) < self.max_recording_bytes:
                        rec.extend(message)

                    continue

                # ---- control messages --------------------------------
                try:
                    msg = json.loads(message)
                except ValueError:
                    continue

                kind = msg.get("type")

                if kind == "hello":

                    if self.token and msg.get("token") != self.token:
                        await self._send(ws, json.dumps(
                            {"type": "error", "message": "invalid token"}
                        ))
                        print(f"[REMOTE] {info['name']}: invalid token, "
                              f"connection refused")
                        return

                    role = msg.get("role", "ptt")
                    info["role"] = role if role in ("ptt", "listener", "robot") \
                        else "ptt"
                    info["name"] = str(msg.get("name") or info["name"])

                    if info["role"] == "robot" and self.robot is None:
                        await self._send(ws, json.dumps(
                            {"type": "error",
                             "message": "robot support is switched off"}
                        ))
                        return

                    if info["role"] != "robot" and not self.accept_audio:
                        await self._send(ws, json.dumps(
                            {"type": "error", "message":
                             "audio devices are switched off "
                             "(start the assistant with --remote)"}
                        ))
                        print(f"[REMOTE] {info['name']}: audio devices need "
                              f"--remote, connection refused")
                        return

                    self._clients[ws] = info

                    print(f"\n[REMOTE] {info['name']} connected "
                          f"as {info['role']} ({ws.remote_address[0]})")

                    if info["role"] == "robot":
                        await self._send(ws, json.dumps({"type": "welcome"}))
                        self.robot.on_connect(ws, info["name"], msg,
                                              ws.remote_address[0])
                        continue

                    await self._send(ws, json.dumps({
                        "type": "welcome",
                        "sample_rate": self.sample_rate,
                        "channels": 1,
                        "format": "s16le",
                        "mood": self.mood,
                    }))

                    await self._send(ws, json.dumps(
                        {"type": "state", "state": self._state()}
                    ))

                elif ws in self._clients and info["role"] == "robot":

                    if self.robot is not None:
                        self.robot.on_message(ws, msg)

                elif kind in ("view", "view_ack") and ws in self._clients:

                    if self.views is not None:
                        if kind == "view":
                            self.views.on_view(ws, msg)
                        else:
                            self.views.on_ack(ws)

                elif ws not in self._clients or info["role"] != "ptt":

                    continue

                elif kind == "start":

                    if self.busy.is_set():
                        info["recording"] = None
                        await self._send(ws, json.dumps({"type": "busy"}))
                    else:
                        info["recording"] = bytearray()
                        info["last_audio"] = loop.time()
                        print(f"\n[REMOTE] Recording from {info['name']}...")

                elif kind == "stop":

                    rec = info["recording"]
                    info["recording"] = None

                    if rec is None:
                        # Rejected or given up: the device waits for a state.
                        await self._send(ws, json.dumps(
                            {"type": "state", "state": self._state()}
                        ))
                        continue

                    seconds = len(rec) / (self.sample_rate * 2)

                    if len(rec) < self.min_recording_bytes:
                        print(f"[REMOTE] Too short ({seconds:.2f}s) - "
                              f"ignored.")
                        await self._send(ws, json.dumps(
                            {"type": "state", "state": "idle"}
                        ))
                        continue

                    audio = np.frombuffer(
                        bytes(rec[:len(rec) // 2 * 2]), dtype="<i2"
                    ).astype(np.float32) / 32768.0

                    try:
                        self.recordings.put_nowait((audio, ws))
                    except queue.Full:
                        await self._send(ws, json.dumps({"type": "busy"}))
                        continue

                    print(f"[REMOTE] Received {seconds:.2f}s of audio "
                          f"from {info['name']}.")

                    await self._send(ws, json.dumps(
                        {"type": "state", "state": "processing"}
                    ))

        except Exception as error:  # noqa: BLE001
            if type(error).__name__ not in ("ConnectionClosedOK",
                                            "ConnectionClosedError"):
                print(f"[REMOTE] {info['name']}: {error!r}")

        finally:

            if self._clients.pop(ws, None) is not None:
                print(f"\n[REMOTE] {info['name']} disconnected"
                      + (" during a recording (dropped)." if info["recording"] is not None else "."))
                if info["role"] == "robot" and self.robot is not None:
                    self.robot.on_disconnect(ws)
                if self.views is not None:
                    self.views.on_disconnect(ws)
