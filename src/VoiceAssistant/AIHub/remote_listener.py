"""
Example "listener" node for the Robofriend voice assistant.

Subscribes to the assistant's audio output over the network and plays
every spoken reply on this machine's speakers, e.g. on a Raspberry Pi.

    pip install websockets sounddevice numpy
    (Raspberry Pi OS also needs:  sudo apt install libportaudio2)

    python remote_listener.py --server 192.168.1.20
    python remote_listener.py --server 192.168.1.20 --list-devices
"""

import argparse
import asyncio
import json
import socket

import sounddevice as sd
from websockets.asyncio.client import connect


async def listen(url, token, device, name):

    stream = None

    async with connect(url, max_size=2 ** 20) as ws:

        await ws.send(json.dumps({
            "type": "hello",
            "role": "listener",
            "name": name,
            "token": token,
        }))

        async for message in ws:

            if isinstance(message, bytes):
                if stream is not None:
                    # Blocks only briefly: the server sends at real-time pace.
                    await asyncio.to_thread(stream.write, message)
                continue

            msg = json.loads(message)
            kind = msg.get("type")

            if kind == "welcome":
                print(f"Connected to {url}, waiting for replies...")

            elif kind == "audio_start":
                if stream is None:
                    stream = sd.RawOutputStream(
                        samplerate=msg["sample_rate"],
                        channels=msg["channels"],
                        dtype="int16",
                        device=device,
                    )
                stream.start()
                print(f"[audio] {msg['bytes'] / 2 / msg['sample_rate']:.1f}s")

            elif kind == "audio_end" and stream is not None:
                # stop() returns after the buffered audio has been played.
                await asyncio.to_thread(stream.stop)

            elif kind == "state":
                print(f"[state] {msg['state']}")

            elif kind == "mood":
                print(f"[mood] {msg['mood']}")

            elif kind == "error":
                print("[error]", msg.get("message"))


async def main():

    parser = argparse.ArgumentParser()
    parser.add_argument("--server", required=False,
                        help="IP or host name of the assistant PC")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--token", default=None)
    parser.add_argument("--device", type=int, default=None,
                        help="Output device index")
    parser.add_argument("--name", default=socket.gethostname())
    parser.add_argument("--list-devices", action="store_true")
    args = parser.parse_args()

    if args.list_devices:
        print(sd.query_devices())
        return

    if not args.server:
        parser.error("--server is required")

    url = f"ws://{args.server}:{args.port}"

    while True:
        try:
            await listen(url, args.token, args.device, args.name)
        except Exception as error:  # noqa: BLE001
            print(f"Connection to {url} lost ({error!r}), retrying in 3s...")
        await asyncio.sleep(3)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
