"""
openHAB item picker: fetches all items from the openHAB REST API and serves
a web page to browse them and choose the ones the robot may use. Every
change is saved at once to config/openhab_selection.json (an earlier
selection there is loaded again).

    python openhab\\openhab_picker.py [--url http://172.22.0.65:8080] [--port 8099]

then open http://localhost:8099 (opened automatically).
"""

import argparse
import json
import os
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
SELECTION = os.path.normpath(os.path.join(HERE, "..", "config", "openhab_selection.json"))
TEMPLATE = os.path.join(HERE, "item_picker.html")


def location(item, groups):
    """Chain of group labels from the top, e.g. 'B Building / Smart Living Lab / Kitchen'."""
    chain, seen = [], set()
    names = item.get("groupNames") or []
    while names and names[0] in groups and names[0] not in seen:
        seen.add(names[0])
        g = groups[names[0]]
        chain.insert(0, g.get("label") or g["name"])
        names = g.get("groupNames") or []
    return " / ".join(chain) or "(no group)"


def fetch_items(url, token=None):
    headers = {"Accept": "application/json"}
    if token:
        headers["Authorization"] = f"Bearer {token}"
    req = urllib.request.Request(url.rstrip("/") + "/rest/items", headers=headers)
    with urllib.request.urlopen(req, timeout=20) as r:
        items = json.loads(r.read().decode("utf-8", "replace"))

    groups = {i["name"]: i for i in items if i["type"] == "Group"}
    rows = []
    for i in items:
        sd = i.get("stateDescription") or {}
        rows.append({
            "name": i["name"],
            "label": (i.get("label") or "").strip(),
            "type": i["type"],
            "state": i.get("state"),
            "tags": i.get("tags") or [],
            "location": location(i, groups),
            "readOnly": bool(sd.get("readOnly")),
            "options": [o.get("value") for o in sd.get("options") or []],
            "min": sd.get("minimum"),
            "max": sd.get("maximum"),
        })
    rows.sort(key=lambda r: (r["location"], r["label"].lower()))
    return rows


def load_selection():
    if not os.path.exists(SELECTION):
        return {}
    with open(SELECTION, encoding="utf-8") as f:
        return {s["item"]: s for s in json.load(f).get("items", [])}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--url", default="http://172.22.0.65:8080", help="openHAB base URL")
    p.add_argument("--token", default=None, help="openHAB API token (if the REST API needs one)")
    p.add_argument("--port", type=int, default=8099)
    p.add_argument("--no-open", action="store_true", help="do not open the browser")
    args = p.parse_args()

    rows = fetch_items(args.url, args.token)
    by_name = {r["name"]: r for r in rows}
    print(f"{len(rows)} items from {args.url}")

    class Handler(BaseHTTPRequestHandler):

        def _send(self, code, body, ctype):
            data = body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == "/":
                with open(TEMPLATE, encoding="utf-8") as f:
                    self._send(200, f.read(), "text/html; charset=utf-8")
            elif self.path == "/data":
                self._send(200, json.dumps({"url": args.url, "items": rows,
                                            "selection": load_selection()}, ensure_ascii=False),
                           "application/json; charset=utf-8")
            else:
                self._send(404, "not found", "text/plain")

        def do_POST(self):
            if self.path != "/save":
                return self._send(404, "not found", "text/plain")
            sel = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            items = []
            for name, s in sel.items():
                r = by_name.get(name, {})
                items.append({"item": name, "id": s.get("id", ""), "description": s.get("description", ""),
                              "label": r.get("label"), "type": r.get("type"), "location": r.get("location"),
                              "readOnly": r.get("readOnly"), "tags": r.get("tags")})
            items.sort(key=lambda s: (s["location"] or "", s["label"] or ""))
            with open(SELECTION, "w", encoding="utf-8") as f:
                json.dump({"url": args.url, "items": items}, f, ensure_ascii=False, indent=2)
            self._send(200, json.dumps({"saved": len(items)}), "application/json")

        def log_message(self, *a):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    print(f"item picker on http://localhost:{args.port}  - selection: {SELECTION}  (Ctrl+C to stop)")
    if not args.no_open:
        webbrowser.open(f"http://localhost:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
