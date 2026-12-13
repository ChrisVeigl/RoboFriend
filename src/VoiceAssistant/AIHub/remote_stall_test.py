"""
Test of the push-to-talk recordings in robofriend/remote_audio.py when the
device or its connection misbehaves: a device that stops sending in the
middle of a recording (hangs, WiFi stuck) or disconnects must not leave the
server "recording" forever. No hardware and no speech models are needed:

    python remote_stall_test.py
"""

import asyncio
import json
import sys

from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosed

from robofriend.remote_audio import RemoteAudioServer
from robot_link_test import free_port

STALL = 1.5                                      # seconds, short for the test
FRAME = bytes(3200)                              # 100 ms of silence

fails = 0


def check(ok, what):
    global fails
    print(("PASS  " if ok else "FAIL  ") + what)
    if not ok:
        fails += 1


async def next_json(ws, kind, timeout=5.0):
    """The next text message of this type, or None."""

    async def read():
        while True:
            message = await ws.recv()
            if isinstance(message, str) and json.loads(message).get("type") == kind:
                return json.loads(message)

    try:
        return await asyncio.wait_for(read(), timeout)      # asyncio.timeout() needs Python 3.11
    except (asyncio.TimeoutError, ConnectionClosed):
        return None


async def hello(url):
    ws = await connect(url)
    await ws.send(json.dumps({"type": "hello", "role": "ptt", "name": "test-box"}))
    await next_json(ws, "welcome")
    await next_json(ws, "state")
    return ws


async def run(server, url):

    def recording():
        return any(info["recording"] is not None for info in server._clients.values())

    # ---- a normal recording still arrives ----
    ws = await hello(url)
    await ws.send(json.dumps({"type": "start"}))
    for _ in range(8):
        await ws.send(FRAME)
    await ws.send(json.dumps({"type": "stop"}))
    state = await next_json(ws, "state")
    check(state and state["state"] == "processing" and server.recordings.qsize() == 1,
          "a complete recording is handed to the assistant")
    server.recordings.get_nowait()

    # ---- slow, but still sending: not given up ----
    await ws.send(json.dumps({"type": "start"}))
    for _ in range(4):
        await ws.send(FRAME * 2)
        await asyncio.sleep(STALL * 0.6)
    check(recording(), "a slow device that keeps sending is not given up")
    await ws.send(json.dumps({"type": "stop"}))
    await next_json(ws, "state")
    check(server.recordings.qsize() == 1, "... and its recording arrives")
    server.recordings.get_nowait()

    # ---- the device stops sending in the middle ----
    await ws.send(json.dumps({"type": "start"}))
    await ws.send(FRAME * 5)
    state = await next_json(ws, "state", STALL + 3)
    check(state and state["state"] == "idle" and not recording(),
          "a recording without audio is given up and the device is told 'idle'")

    # ---- its late "stop" must not leave it waiting for an answer ----
    await ws.send(json.dumps({"type": "stop"}))
    state = await next_json(ws, "state")
    check(state and state["state"] == "idle" and server.recordings.empty(),
          "a late 'stop' is answered with the state, nothing is handed on")

    # ---- afterwards the device can talk again ----
    await ws.send(json.dumps({"type": "start"}))
    for _ in range(8):
        await ws.send(FRAME)
    await ws.send(json.dumps({"type": "stop"}))
    await next_json(ws, "state")
    check(server.recordings.qsize() == 1, "the next recording works again")
    server.recordings.get_nowait()

    # ---- the device disappears during a recording ----
    await ws.send(json.dumps({"type": "start"}))
    await ws.send(FRAME * 5)
    await ws.close()
    await asyncio.sleep(0.5)
    check(not server._clients and server.recordings.empty(), "a device that disconnects while recording is dropped")


def main():

    port = free_port()
    server = RemoteAudioServer(host="127.0.0.1", port=port, token=None, stall_seconds=STALL)
    server.start()

    asyncio.run(run(server, f"ws://127.0.0.1:{port}"))

    print("\nall tests passed" if not fails else f"\n{fails} test(s) FAILED")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
