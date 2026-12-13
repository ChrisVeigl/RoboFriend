"""
Smart home simulator for the Robofriend skills demo.

A tiny REST server (Python standard library only) with a few fake devices,
and a web page that shows them in a floor plan:

    python smart_home_sim/smart_home_server.py        then open http://localhost:8080

REST API (JSON)
    GET  /api/devices              all devices
    GET  /api/devices/<id>         one device
    POST /api/devices/<id>         change it, body e.g. {"on": true}
    GET  /api/log                  the last requests (for the web page)

Devices and their fields
    kitchen_light      on (bool)
    living_room_light  on (bool), brightness (1..100)
    tv                 on (bool), channel (1..9)
    radio              on (bool), station (text), volume (0..100)
    shutters           position (0 = open .. 100 = closed)
    door               open (bool, read only); POST {"action": "open"} opens it for 10 s
                       (again from the start if it is sent while the door is open)
"""

import argparse
import copy
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))

DOOR_OPEN_SECONDS = 10

STATIONS = ["FM4", "Oe1", "Radio Wien", "Jazz FM"]

devices = {
    "kitchen_light": {"name": "Kitchen light", "on": False},
    "living_room_light": {"name": "Living room light", "on": False, "brightness": 80},
    "tv": {"name": "TV", "on": False, "channel": 1},
    "radio": {"name": "Radio", "on": False, "station": STATIONS[0], "volume": 40},
    "shutters": {"name": "Window shutters", "position": 0},
    "door": {"name": "Front door", "open": False},
}

log = []                       # [{"time", "method", "path", "body", "status"}]
lock = threading.Lock()


def _clamp(value, low, high):
    return max(low, min(high, int(round(float(value)))))


door_close_at = 0.0            # time.monotonic() at which the open door closes


def _close_door_later():
    while True:
        with lock:
            left = door_close_at - time.monotonic()
            if left <= 0:
                devices["door"]["open"] = False
                return
        time.sleep(left)


def apply_change(device_id, body):
    """Validate and apply a change. Returns (status, response)."""

    device = devices[device_id]

    if not isinstance(body, dict):
        return 400, {"error": "body must be a JSON object"}

    try:

        if device_id == "door":
            if body.get("action") != "open":
                return 400, {"error": 'door only supports {"action": "open"}'}
            global door_close_at
            door_close_at = time.monotonic() + DOOR_OPEN_SECONDS
            if not device["open"]:
                device["open"] = True
                threading.Thread(target=_close_door_later, daemon=True).start()
            return 200, device

        for key, value in body.items():

            if key == "on" and "on" in device:
                device["on"] = bool(value)
            elif key == "brightness" and "brightness" in device:
                device["brightness"] = _clamp(value, 1, 100)
            elif key == "channel" and "channel" in device:
                device["channel"] = _clamp(value, 1, 9)
            elif key == "volume" and "volume" in device:
                device["volume"] = _clamp(value, 0, 100)
            elif key == "station" and "station" in device:
                device["station"] = str(value)
            elif key == "position" and "position" in device:
                device["position"] = _clamp(value, 0, 100)
            else:
                return 400, {"error": f"'{device_id}' has no field '{key}'"}

    except (TypeError, ValueError):
        return 400, {"error": "invalid value"}

    return 200, device


class Handler(BaseHTTPRequestHandler):

    def _send(self, status, data, content_type="application/json"):

        body = data if isinstance(data, bytes) else json.dumps(data).encode("utf-8")

        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _log(self, status, body=None):

        if self.path == "/api/log" or (self.command == "GET" and self.headers.get("X-Poll")):
            return                         # the web page's own polling

        agent = self.headers.get("User-Agent", "")
        client = ("web page" if self.headers.get("X-Source") == "web"
                  else "robot" if agent.startswith("Python-urllib")
                  else agent.split("/")[0] or self.client_address[0])

        log.append({"time": time.strftime("%H:%M:%S"), "method": self.command,
                    "path": self.path, "body": body, "status": status, "client": client})
        del log[:-50]

        print(f"{self.command} {self.path} {body or ''} -> {status}")

    def log_message(self, *args):
        pass                               # quiet, we print our own log

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, PUT, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type, Authorization")
        self.end_headers()

    def do_GET(self):

        path = self.path.split("?")[0].rstrip("/")

        if path in ("", "/index.html"):
            with open(os.path.join(HERE, "index.html"), "rb") as f:
                return self._send(200, f.read(), "text/html; charset=utf-8")

        with lock:

            if path == "/api/devices":
                self._log(200)
                return self._send(200, copy.deepcopy(devices))

            if path == "/api/log":
                return self._send(200, list(log))

            if path.startswith("/api/devices/"):
                device_id = path.rsplit("/", 1)[1]
                if device_id in devices:
                    self._log(200)
                    return self._send(200, {"id": device_id, **devices[device_id]})

        self._log(404)
        self._send(404, {"error": "not found"})

    def do_POST(self):

        path = self.path.split("?")[0].rstrip("/")
        length = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(length).decode("utf-8", "replace") if length else ""

        try:
            body = json.loads(raw) if raw else {}
        except ValueError:
            self._log(400, raw)
            return self._send(400, {"error": "invalid JSON"})

        device_id = path.rsplit("/", 1)[1] if path.startswith("/api/devices/") else None

        if device_id not in devices:
            self._log(404, body)
            return self._send(404, {"error": "unknown device"})

        with lock:
            status, response = apply_change(device_id, body)
            self._log(status, body)
            self._send(status, {"id": device_id, **response} if status == 200 else response)

    do_PUT = do_POST


def main():

    parser = argparse.ArgumentParser(description="Smart home simulator")
    parser.add_argument("--host", default="127.0.0.1",
                        help="0.0.0.0 makes it reachable from other computers")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()

    server = ThreadingHTTPServer((args.host, args.port), Handler)

    print(f"Smart home simulator running: http://localhost:{args.port}")
    print("Press CTRL+C to stop.\n")

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
