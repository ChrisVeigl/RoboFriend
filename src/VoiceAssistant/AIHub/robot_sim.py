"""
Simulated PathFollower robot for the Robofriend voice assistant.

Connects to the assistant like the real robot (role "robot") and speaks
the same protocol, so the Robot tab, the map upload and the robot skill
can be tried without hardware:

    python robot_sim.py                           assistant on this computer
    python robot_sim.py --server 192.168.1.20
    python robot_sim.py --nav ../PathFollower/floorplan/nav     start with an exported map

What it does: drives to locations of the uploaded map ("goto kitchen")
along the map's paths, starting wherever it stands near a path; manual
driving with the keys (stops 0.7 s after the last key), STOP, "at
<location> [@degrees]", settings, map upload with the same checks as the
firmware (size, CRC, content). It has no sensors: no obstacles, no
position correction at the guide walls (it never drifts), no teaching.

    pip install websockets
"""

import argparse
import asyncio
import heapq
import json
import math
import os
import random
import re
import struct
import time
import zlib

from websockets.asyncio.client import connect

from robofriend.robot_recording import pack_frame

VERSION = "0.8.4-sim"
LIMITS = {"nodes": 32, "edges": 50, "verts": 1024, "name": 15, "route_pts": 1500,
          "marks": 32, "file": 32768, "chunk": 4096, "guides": 64, "doors": 24}
SPACING_MM = 50.0
SNAP_MM = 800.0              # a goto works while the robot is this close to a path
AT_MM = 200.0                # the robot counts as standing on a location within this distance
CHUNK_PTS = 400
TICK = 0.02


def parse_nav(text):
    """nav.txt -> {"nodes": [...], "edges": [...]}; raises ValueError like the firmware refuses."""

    nodes, edges, guides, doors = [], [], [], []
    version = 0
    started = ended = False
    need = 0

    for number, raw in enumerate(text.split("\n"), 1):

        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if ended:
            raise ValueError(f"line {number}: text after END")

        parts = line.split()
        kw = parts[0]

        try:
            if kw == "NAV":
                if parts[1] not in ("1", "2", "3"):
                    raise ValueError("bad_version")
                version = int(parts[1])
                started = True
            elif not started:
                raise ValueError("no_header")
            elif kw in ("MAPPOSE", "GRID"):
                pass
            elif kw == "GUIDE" and version >= 2 and not need:
                if len(parts) != 7 or len(guides) >= LIMITS["guides"]:
                    raise ValueError("bad_guide")
                guides.append([float(p) for p in parts[1:7]])
            elif kw == "DOOR" and version >= 3 and not need:
                if len(parts) < 8 or len(doors) >= LIMITS["doors"]:
                    raise ValueError("bad_door")
                doors.append([float(p) for p in parts[1:8]])
            elif need:
                if kw != "V":
                    raise ValueError("vertex_expected")
                edges[-1]["pts"].append((float(parts[1]), float(parts[2])))
                need -= 1
            elif kw == "NODE":
                nid = int(parts[1])
                name = line.split(None, 5)[5]
                if nid != len(nodes) or nid >= LIMITS["nodes"]:
                    raise ValueError("bad_node_id")
                if not name or len(name.encode()) > LIMITS["name"] or (nid == 0 and name != "home"):
                    raise ValueError("bad_node_name")
                nodes.append({"name": name, "x": float(parts[2]), "y": float(parts[3]),
                              "th": None if parts[4] == "-" else float(parts[4])})
            elif kw == "EDGE":
                a, b, n = int(parts[2]), int(parts[3]), int(parts[4])
                if int(parts[1]) != len(edges) or len(edges) >= LIMITS["edges"]:
                    raise ValueError("bad_edge_id")
                if not (0 <= a < len(nodes) and 0 <= b < len(nodes)) or a == b or n < 2:
                    raise ValueError("bad_edge")
                edges.append({"a": a, "b": b, "pts": []})
                need = n
            elif kw == "END":
                ended = True
            else:
                raise ValueError("unknown_line")
        except (IndexError, ValueError) as error:
            raise ValueError(f"line {number}: {error}") from None

    if not ended or need or not nodes:
        raise ValueError("incomplete_file")
    if sum(len(e["pts"]) for e in edges) > LIMITS["verts"]:
        raise ValueError("too_many_vertices")

    for e in edges:
        e["len"] = sum(math.dist(p, q) for p, q in zip(e["pts"], e["pts"][1:]))

    return {"nodes": nodes, "edges": edges, "guides": guides, "doors": doors}


def valid_grid(data):
    """grid.bin: "NAVG", version 1, width, height, cell size (uint16 each), 4 unused bytes, then the bits."""

    if len(data) < 16 or data[:4] != b"NAVG":
        return False

    version, w, h, cell = struct.unpack_from("<4H", data, 4)

    return version == 1 and cell > 0 and len(data) >= 16 + (w + 7) // 8 * h


def _node_route(nav, start, goal):
    """Dijkstra over the edges: (length, [points of the edges in travel order]) or None."""

    dist = {start: 0.0}
    prev = {}
    heap = [(0.0, start)]

    while heap:
        d, u = heapq.heappop(heap)
        if d > dist.get(u, 1e18):
            continue
        for k, e in enumerate(nav["edges"]):
            if u not in (e["a"], e["b"]):
                continue
            v = e["b"] if u == e["a"] else e["a"]
            if d + e["len"] < dist.get(v, 1e18):
                dist[v] = d + e["len"]
                prev[v] = (u, k)
                heapq.heappush(heap, (dist[v], v))

    if goal not in dist:
        return None

    chain = []
    node = goal
    while node != start:
        u, k = prev[node]
        chain.append((u, k))
        node = u
    chain.reverse()

    line = [(nav["nodes"][start]["x"], nav["nodes"][start]["y"])]
    for u, k in chain:
        pts = nav["edges"][k]["pts"]
        line.extend((pts if nav["edges"][k]["a"] == u else pts[::-1])[1:])

    return dist[goal], line


def _breadcrumbs(line):
    """Points every 50 mm along a polyline, ending exactly on its last point."""

    out = [line[0]]
    carry = 0.0
    for p, q in zip(line, line[1:]):
        length = math.dist(p, q)
        if length < 1e-3:
            continue
        s = SPACING_MM - carry
        while s < length - 1e-3:
            f = s / length
            out.append((p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1])))
            s += SPACING_MM
        carry = length - (s - SPACING_MM)
    if math.dist(out[-1], line[-1]) > 1.0:
        out.append(line[-1])
    else:
        out[-1] = line[-1]

    return out


def route_points(nav, start, goal):
    """Shortest route between two locations as points every 50 mm, or None."""

    found = _node_route(nav, start, goal)

    return None if found is None else _breadcrumbs(found[1])


def route_from_pose(nav, x, y, goal):
    """
    Route for a robot standing at (x, y) near the paths, like the firmware
    (navRouteFromPose): from the nearest point of the paths along that path
    to whichever end gives the shorter way, then over the graph.
    Returns (points, length mm, distance to the first point) or an error name.
    """

    best = None                                   # (distance, edge, segment, point)
    for k, e in enumerate(nav["edges"]):
        pts = e["pts"]
        for i in range(len(pts) - 1):
            (px, py), (qx, qy) = pts[i], pts[i + 1]
            dx, dy = qx - px, qy - py
            l2 = dx * dx + dy * dy
            t = max(0.0, min(1.0, ((x - px) * dx + (y - py) * dy) / l2)) if l2 > 1e-6 else 0.0
            c = (px + t * dx, py + t * dy)
            d = math.dist((x, y), c)
            if best is None or d < best[0]:
                best = (d, k, i, c)

    node = nav["nodes"][goal]

    if best is None:
        if math.dist((x, y), (node["x"], node["y"])) > SNAP_MM:
            return "no_route"
        return [(node["x"], node["y"])], 0.0, math.dist((x, y), (node["x"], node["y"]))

    d, k, i, c = best
    if d > SNAP_MM:
        return "not_near_a_path"

    e = nav["edges"][k]
    pts = e["pts"]
    back = [c] + pts[i::-1]                       # to the first vertex of the edge (node a)
    ahead = [c] + pts[i + 1:]                     # to its last vertex (node b)
    to_a = sum(math.dist(p, q) for p, q in zip(back, back[1:]))
    to_b = sum(math.dist(p, q) for p, q in zip(ahead, ahead[1:]))
    via_a = _node_route(nav, e["a"], goal)
    via_b = _node_route(nav, e["b"], goal)

    if via_a is None and via_b is None:
        return "no_route"

    if via_b is None or (via_a is not None and to_a + via_a[0] <= to_b + via_b[0]):
        line, length = back + via_a[1][1:], to_a + via_a[0]
    else:
        line, length = ahead + via_b[1][1:], to_b + via_b[0]

    return _breadcrumbs(line), length, d


class SimRobot:

    def __init__(self, name, token, nav_dir=None, speed=1.0):
        self.boot = random.getrandbits(31) | 1     # like the firmware: a new number per start

        self.name = name
        self.token = token
        self.speed = speed                       # time factor: 5 = five times faster than the real robot
        self.ws = None
        self.unexpected = []                     # message types a robot should not get (for tests)

        self.x = self.y = self.th = 0.0          # mm, mm, rad (homebase frame)
        self.v = self.w = 0.0
        self.state = "IDLE"
        self.pose_unsure = 0            # 1: position restored after a reset, 2: unknown (status "pu")
        self.node = 0                            # location the robot stands at (-1 = somewhere else)
        self.route = []
        self.route_active = False                # a goto is in progress: the hub shows the route
        self.route_i = 0
        self.target = None
        self.tele = (0.0, 0.0)
        self.key_deadline = 0.0

        self.nav = None
        self.nav_crc = 0
        self.grid = None
        self.mappose = None                      # homebase in the map frame (mm, mm, rad), for the grid
        self.tofrec = False                      # "tofrec on": sensor frames are sent
        self.tof_time = 0.0                      # robot time (s)
        self.tof_due = 0.0
        self.tof_frames = []                     # frames waiting to be sent

        self.settings = {
            "vCruise": {"v": 100, "mn": 40, "mx": 400}, "vTeleop": {"v": 120, "mn": 30, "mx": 300},
            "wTeleop": {"v": 1.0, "mn": 0.3, "mx": 2.0}, "lookahead": {"v": 150, "mn": 80, "mx": 350},
            "resumeMs": {"v": 3000, "mn": 0, "mx": 30000}, "obstStop": {"v": 250, "mn": 100, "mx": 800},
            "halfWidth": {"v": 100, "mn": 40, "mx": 300}, "cliffOn": {"v": 1},
            "cliffStop": {"v": 200, "mn": 100, "mx": 600}, "guideOn": {"v": 1}, "sideGuideOn": {"v": 1},
            "snap": {"v": 1}, "tofOffsetX": {"v": 45, "mn": -100, "mx": 300}, "col0Left": {"v": 1},
            "motorInvL": {"v": 0}, "motorInvR": {"v": 0},
        }

        self.events = []
        self.ev_sent = 0
        self.path_ver = 1
        self.path_sent = 0
        self.send_settings = True
        self.upload = None                       # {"name", "size", "crc", "data"}
        self.started = time.monotonic()

        if nav_dir:
            with open(os.path.join(nav_dir, "nav.txt"), "rb") as f:
                self.set_nav(f.read())
            grid = os.path.join(nav_dir, "grid.bin")
            if os.path.exists(grid):
                with open(grid, "rb") as f:
                    self.grid = f.read()

    # ---- robot behaviour ----

    def emit(self, **data):
        line = json.dumps(data, separators=(",", ":"))
        print("[SIM]", line)
        self.events.append(line)

    def set_nav(self, data):
        self.nav = parse_nav(data.decode("utf-8"))
        self.nav_crc = zlib.crc32(data)
        pose = re.search(r"^MAPPOSE\s+(\S+)\s+(\S+)\s+(\S+)", data.decode("utf-8"), re.M)
        self.mappose = (float(pose.group(1)), float(pose.group(2)), math.radians(float(pose.group(3)))) if pose else None
        self.emit(event="nav_loaded", nodes=len(self.nav["nodes"]), edges=len(self.nav["edges"]),
                  guides=len(self.nav["guides"]), doors=len(self.nav["doors"]), grid=1 if self.grid else 0, crc=self.nav_crc)
        self.node_from_pose()

    def find_node(self, text):
        if not self.nav:
            return -1
        text = (text or "").strip()
        if text.isdigit():
            return int(text) if int(text) < len(self.nav["nodes"]) else -1
        for i, n in enumerate(self.nav["nodes"]):
            if n["name"].lower() == text.lower():
                return i
        return -1

    def abort(self, why):
        if self.state != "IDLE":
            self.emit(event="aborted", reason=why)
        if self.state in ("FOLLOW", "ALIGN", "OVERRIDE"):
            self.end_route()
        self.state = "IDLE"
        self.tele = (0.0, 0.0)
        self.v = self.w = 0.0

    def end_route(self):
        """The hub stops showing the route."""
        self.route = []
        self.route_active = False
        self.path_ver += 1

    def node_from_pose(self):
        self.node = -1
        for i, n in enumerate(self.nav["nodes"] if self.nav else []):
            if math.dist((self.x, self.y), (n["x"], n["y"])) <= AT_MM:
                self.node = i
                break

    def command(self, text):

        parts = text.strip().split(None, 1)
        if not parts:
            return
        cmd = parts[0].lower()
        arg = parts[1] if len(parts) > 1 else ""

        if cmd == "goto":
            if self.state != "IDLE":
                self.emit(error="busy")
            elif not self.nav:
                self.emit(error="no_map_and_no_trained_path")
            elif self.pose_unsure:
                self.emit(error="position_unconfirmed" if self.pose_unsure == 1 else "position_unknown")
            else:
                goal = self.find_node(arg)
                if goal < 0:
                    self.emit(error="unknown_location")
                    return
                found = route_from_pose(self.nav, self.x, self.y, goal)
                if isinstance(found, str):
                    self.emit(error=found)
                    return
                pts, length, start_dist = found
                name = self.nav["nodes"][goal]["name"]
                origin = self.nav["nodes"][self.node]["name"] if self.node >= 0 else ""
                self.route, self.route_i, self.target = pts, 0, goal
                self.route_active = True
                self.path_ver += 1
                self.state = "FOLLOW"
                self.emit(event="goto", mark=name, map=1, points=len(pts), len_mm=round(length),
                          to_path_mm=round(start_dist), **{"from": origin})
        elif cmd == "at":
            heading = None
            if " @" in arg:
                arg, _, deg = arg.rpartition(" @")
                try:
                    heading = math.radians(float(deg))
                except ValueError:
                    heading = None
            i = self.find_node(arg)
            if self.state != "IDLE":
                self.emit(error="busy")
            elif i < 0:
                self.emit(error="unknown_location")
            else:
                n = self.nav["nodes"][i]
                self.x, self.y = n["x"], n["y"]
                if heading is not None:
                    self.th = heading
                elif n["th"] is not None:
                    self.th = math.radians(n["th"])
                self.node = i
                self.pose_unsure = 0
                self.emit(event="relocalized_manually", mark=n["name"], map=1,
                          th_deg=round(math.degrees(self.th), 1),
                          heading="given" if heading is not None else "location" if n["th"] is not None else "kept")
        elif cmd == "place":
            try:
                x, y, deg = (float(v) for v in arg.split())
            except ValueError:
                self.emit(error="bad_args", usage="place <x_mm> <y_mm> <deg>")
                return
            if self.state != "IDLE":
                self.emit(error="busy", hint="stop the robot first")
            else:
                self.x, self.y, self.th = x, y, math.radians(deg)
                self.node_from_pose()
                self.pose_unsure = 0
                self.emit(event="relocalized_manually", mark="", map=1 if self.nav else 0, x=round(x), y=round(y),
                          th_deg=round((deg + 180) % 360 - 180, 1), heading="given")
        elif cmd == "confirm":
            if self.pose_unsure == 2:
                self.emit(error="position_unknown")
            else:
                self.pose_unsure = 0
                self.emit(event="pose_confirmed", x=round(self.x), y=round(self.y),
                          th_deg=round(math.degrees(self.th), 1))
        elif cmd == "list":
            for i, n in enumerate(self.nav["nodes"] if self.nav else []):
                self.emit(location=i, name=n["name"], x=round(n["x"]), y=round(n["y"]), th_deg=n["th"],
                          here=1 if i == self.node else 0)
        elif cmd == "guide":
            self.emit(guide={"on": 1, "surfaces": len(self.nav["guides"]) if self.nav else 0,
                             "doors": len(self.nav["doors"]) if self.nav else 0, "frames": 0, "updates": 0,
                             "fixes": 0, "lines": 0, "matched": 0, "no_line": 0, "no_surface": 0, "ambiguous": 0,
                             "bad_fit": 0, "blind_mm": 0, "max_us": 0})
        elif cmd == "status":
            self.emit(state=self.state, x=round(self.x), y=round(self.y), th_deg=round(math.degrees(self.th), 1))
        elif cmd in ("!", "stop"):
            self.abort("hub")
        elif cmd == "tofrec":
            if arg:
                self.tofrec = arg.strip().lower() == "on"
            self.emit(event="tofrec", on=1 if self.tofrec else 0)
        else:
            self.emit(error="not_available_in_the_simulator", command=cmd)

    # ---- a distance sensor made from the drivable grid (for the recording function) ----

    def grid_free(self, x, y):
        """True if the point of the homebase frame (mm) is drivable. Without a grid everything is."""

        if not self.grid or self.mappose is None:
            return True

        mx, my, mth = self.mappose
        c, s = math.cos(mth), math.sin(mth)
        _, w, h, cell = struct.unpack_from("<4H", self.grid, 4)
        col, row = int((mx + c * x - s * y) // cell), int((my + s * x + c * y) // cell)

        if not (0 <= col < w and 0 <= row < h):
            return False

        return bool(self.grid[16 + row * ((w + 7) // 8) + col // 8] >> (col % 8) & 1)

    def tof_frame(self):
        """
        What the sensor would see: per column the first cell that is not
        drivable, in the two middle rows of zones. The grid keeps the robot's
        radius away from the walls, so they appear about 15 cm too near, and
        there is no furniture smaller than a grid cell. Good enough to try
        the recording; real data looks different.
        """

        offset = self.settings["tofOffsetX"]["v"]
        zones = {}

        for col in range(8):
            az = math.radians((3.5 - col) * 5.625)
            for dist in range(100, 3500, 40):
                fx, fy = offset + dist * math.cos(az), dist * math.sin(az)
                if not self.grid_free(self.x + math.cos(self.th) * fx - math.sin(self.th) * fy,
                                      self.y + math.sin(self.th) * fx + math.cos(self.th) * fy):
                    dist += random.uniform(-15, 15)
                    fx, fy = offset + dist * math.cos(az), dist * math.sin(az)
                    zones[3 * 8 + col] = (5, fx, fy, 120 + dist * 0.05)
                    zones[4 * 8 + col] = (5, fx, fy, max(45, 120 - dist * 0.05))
                    break

        th = math.degrees(math.atan2(math.sin(self.th), math.cos(self.th)))

        return pack_frame(self.tof_time * 1000, self.x, self.y, th, self.state, True, zones)

    def key(self, k):
        vt, wt = self.settings["vTeleop"]["v"], self.settings["wTeleop"]["v"]
        moves = {"8": (vt, 0.0), "2": (-vt, 0.0), "4": (0.0, wt), "6": (0.0, -wt),
                 "7": (0.8 * vt, 0.5), "9": (0.8 * vt, -0.5)}
        if k == "0":
            if self.state == "OVERRIDE":
                self.state = "FOLLOW"
                self.emit(event="rejoin")
            return
        if self.state in ("FOLLOW", "ALIGN"):
            self.state = "OVERRIDE"
            self.emit(event="override", reason="manual" if k in moves else "paused")
        elif self.state == "IDLE" and k in moves:
            self.state = "MANUAL"
        if self.state in ("MANUAL", "OVERRIDE"):
            self.tele = moves.get(k, (0.0, 0.0))
            self.key_deadline = time.monotonic() + 0.7 if k in moves else 0.0
            if k in moves:
                self.node = -1

    def step(self, dt):

        self.tof_time += dt
        if self.tofrec and self.tof_time >= self.tof_due:        # 15 frames per second of robot time
            self.tof_due = self.tof_time + 1 / 15
            if len(self.tof_frames) < 30:
                self.tof_frames.append(self.tof_frame())

        if self.state in ("MANUAL", "OVERRIDE"):
            if self.key_deadline and time.monotonic() > self.key_deadline:    # dead-man
                self.key_deadline = 0.0
                self.tele = (0.0, 0.0)
            self.v, self.w = self.tele
            if self.state == "MANUAL" and self.tele == (0.0, 0.0):
                self.state = "IDLE"

        elif self.state == "FOLLOW":
            goal = self.route[-1]
            while self.route_i < len(self.route) - 1 and \
                    math.dist((self.x, self.y), self.route[self.route_i]) < 150.0:
                self.route_i += 1
            tx, ty = self.route[self.route_i]
            alpha = math.atan2(ty - self.y, tx - self.x) - self.th
            alpha = math.atan2(math.sin(alpha), math.cos(alpha))
            if math.dist((self.x, self.y), goal) < 40.0:
                self.v = self.w = 0.0
                self.state = "ALIGN"
            elif abs(alpha) > math.radians(60):
                self.v, self.w = 0.0, math.copysign(1.5, alpha)
            else:
                rem = math.dist((self.x, self.y), goal)
                self.v = min(self.settings["vCruise"]["v"] * max(0.35, 1 - 0.7 * abs(alpha) / (math.pi / 2)),
                             60 + 0.8 * rem)
                self.w = max(-1.8, min(1.8, 2.0 * alpha))

        elif self.state == "ALIGN":
            node = self.nav["nodes"][self.target]
            err = 0.0
            if node["th"] is not None:
                err = math.radians(node["th"]) - self.th
                err = math.atan2(math.sin(err), math.cos(err))
            if abs(err) < math.radians(4):
                self.v = self.w = 0.0
                self.x, self.y = node["x"], node["y"]
                self.node = self.target
                self.state = "IDLE"
                self.end_route()
                self.emit(event="arrived", mark=node["name"], map=1, guide_fixes=0, blind_mm=0)
            else:
                self.v, self.w = 0.0, math.copysign(max(0.5, min(1.5, 2.0 * abs(err))), err)

        else:
            self.v = self.w = 0.0

        self.th += self.w * dt
        self.x += self.v * math.cos(self.th) * dt
        self.y += self.v * math.sin(self.th) * dt

        if self.node >= 0 and self.nav and math.dist(
                (self.x, self.y), (self.nav["nodes"][self.node]["x"], self.nav["nodes"][self.node]["y"])) > AT_MM:
            self.node = -1

    # ---- link ----

    async def send(self, obj):
        await self.ws.send(json.dumps(obj, separators=(",", ":")))

    async def send_status(self):
        target = self.nav["nodes"][self.target]["name"] if self.nav and self.target is not None \
            and self.state in ("FOLLOW", "ALIGN", "OVERRIDE") else ""
        th = math.degrees(math.atan2(math.sin(self.th), math.cos(self.th)))
        await self.send({
            "type": "status", "s": self.state, "x": round(self.x), "y": round(self.y), "th": round(th, 1),
            "v": round(self.v), "w": round(self.w, 2), "idx": self.route_i, "tgt": target,
            "at": self.nav["nodes"][self.node]["name"] if self.nav and 0 <= self.node < len(self.nav["nodes"]) else "",
            "obst": 9999, "cliff": 9999, "blk": 0, "clf": 0, "fl": 1, "tof": 1, "imu": 1, "cal": 1, "pu": self.pose_unsure,
            "nm": 0, "pv": self.path_ver, "sv": 0, "ev": len(self.events),
            "src": "nav" if self.route_active else "path", "rssi": -55,
            "nav": {"ok": 1 if self.nav else 0, "crc": self.nav_crc,
                    "nodes": len(self.nav["nodes"]) if self.nav else 0,
                    "edges": len(self.nav["edges"]) if self.nav else 0, "grid": 1 if self.grid else 0,
                    "guides": len(self.nav["guides"]) if self.nav else 0,
                    "doors": len(self.nav["doors"]) if self.nav else 0},
            "gf": {"on": 1, "n": 0, "blind": 0},
            "mem": {"free": 160000, "blk": 110000, "min": 150000}, "rec": 1 if self.tofrec else 0,
            "up": int(time.monotonic() - self.started)})

    async def send_path(self):
        pts = self.route
        self.path_sent = self.path_ver
        await self.send({"type": "path", "v": self.path_ver, "src": "nav" if self.route_active else "path",
                         "n": len(pts), "nb": 0, "marks": []})
        for first in range(0, len(pts), CHUNK_PTS):
            part = pts[first:first + CHUNK_PTS]
            flat = [max(-32767, min(32767, round(c / 10.0))) for p in part for c in p]
            await self.ws.send(b"PATH" + struct.pack(f"<H{len(flat)}h", first, *flat))

    async def file_result(self, name, err=None):
        if err is None:
            await self.send({"type": "file_ok", "name": name})
        else:
            await self.send({"type": "file_error", "name": name, "err": err})

    async def on_text(self, msg):

        kind = msg.get("type")

        if kind == "error":
            print("[SIM] The assistant refused the connection:", msg.get("message"))
        elif kind == "stop":
            self.abort("hub")
        elif kind == "key":
            self.key(str(msg.get("k", ""))[:1])
        elif kind == "cmd":
            text = str(msg.get("c", ""))
            if msg.get("id") is not None:
                await self.send({"type": "ack", "id": msg["id"], "ok": True})
            self.command(text)
        elif kind == "get":
            if msg.get("what") == "path":
                self.path_sent = 0
            elif msg.get("what") == "settings":
                self.send_settings = True
        elif kind == "set":
            for key, value in (msg.get("values") or {}).items():
                entry = self.settings.get(key)
                if entry is None:
                    continue
                value = float(value)
                if "mn" in entry:
                    entry["v"] = max(entry["mn"], min(entry["mx"], value))
                else:
                    entry["v"] = 1 if value >= 0.5 else 0
            self.send_settings = True
        elif kind == "file":
            name, size = str(msg.get("name")), int(msg.get("size", 0))
            self.upload = None
            if name not in ("nav.txt", "grid.bin"):
                await self.file_result("?", "unknown_file")
            elif not 0 < size <= LIMITS["file"]:
                await self.file_result(name, "bad_size")
            elif self.state != "IDLE":
                await self.file_result(name, "robot_not_idle")
            else:
                self.upload = {"name": name, "size": size, "crc": int(msg.get("crc", 0)), "data": bytearray()}
        elif kind == "reboot":
            self.abort("reboot")
            self.emit(status="booting", v=VERSION)
        elif kind != "welcome":
            self.unexpected.append(kind)

    async def on_binary(self, data):

        up = self.upload
        if up is None or data[:4] != b"FILE":
            return

        up["data"].extend(data[4:])

        if len(up["data"]) > up["size"]:
            self.upload = None
            await self.file_result(up["name"], "too_much_data")
        elif len(up["data"]) == up["size"]:
            self.upload = None
            data = bytes(up["data"])
            err = None
            if zlib.crc32(data) != up["crc"]:
                err = "crc_mismatch"
            elif up["name"] == "nav.txt":
                try:
                    self.set_nav(data)
                except (ValueError, UnicodeDecodeError) as error:
                    print("[SIM] nav.txt refused:", error)
                    err = "bad_nav_file"
            elif not valid_grid(data):
                err = "bad_grid_file"
            else:
                self.grid = data
            await self.file_result(up["name"], err)

    async def run(self, url):

        async with connect(url, max_size=2 ** 20) as ws:

            self.ws = ws
            await self.send({"type": "hello", "role": "robot", "name": self.name, "token": self.token,
                             "fw": VERSION, "boot": self.boot, "limits": LIMITS})

            welcome = json.loads(await ws.recv())
            if welcome.get("type") != "welcome":
                print("[SIM] The assistant refused the connection:", welcome.get("message", welcome))
                return

            print("[SIM] Connected to", url)
            self.tofrec = False
            self.tof_frames = []
            self.emit(link="up")
            self.ev_sent = max(0, len(self.events) - 24)
            self.path_sent = 0
            self.send_settings = True

            async def receive():
                async for message in ws:
                    if isinstance(message, bytes):
                        await self.on_binary(message)
                    else:
                        try:
                            await self.on_text(json.loads(message))
                        except ValueError:
                            pass

            receiver = asyncio.create_task(receive())
            last = time.monotonic()
            last_status = 0.0

            try:
                while not receiver.done():
                    await asyncio.sleep(TICK)
                    now = time.monotonic()
                    self.step((now - last) * self.speed)
                    last = now

                    while self.ev_sent < len(self.events):
                        self.ev_sent += 1
                        await self.send({"type": "event", "seq": self.ev_sent, "line": self.events[self.ev_sent - 1]})

                    if now - last_status >= (0.5 if self.state == "IDLE" else 0.1):
                        last_status = now
                        await self.send_status()

                    if self.path_sent != self.path_ver:
                        await self.send_path()

                    while self.tof_frames:
                        await ws.send(self.tof_frames.pop(0))

                    if self.send_settings:
                        self.send_settings = False
                        await self.send({"type": "settings", "values": self.settings})
            finally:
                receiver.cancel()


async def main_loop(robot, url):

    while True:
        try:
            await robot.run(url)
        except OSError as error:
            print(f"[SIM] Cannot reach {url}: {error}")
        except Exception as error:  # noqa: BLE001
            if type(error).__name__ not in ("ConnectionClosedOK", "ConnectionClosedError"):
                raise
            print("[SIM] Connection closed.")
        await asyncio.sleep(3)


def main():

    p = argparse.ArgumentParser(description="Simulated PathFollower robot")
    p.add_argument("--server", default="127.0.0.1", help="computer that runs voice_assistant.py")
    p.add_argument("--port", type=int, default=8765)
    from robofriend.settings import REMOTE_TOKEN  # SERVER_TOKEN of ../common/robofriend_secrets.h
    p.add_argument("--token", default=REMOTE_TOKEN or "",
                   help="REMOTE_TOKEN of the assistant (default: SERVER_TOKEN of the secrets file)")
    p.add_argument("--name", default="pathfollower-sim")
    p.add_argument("--nav", default=None, help="folder with an exported nav.txt (and grid.bin) to start with")
    p.add_argument("--speed", type=float, default=1.0, help="time factor, e.g. 5 = five times faster")
    args = p.parse_args()

    robot = SimRobot(args.name, args.token, args.nav, args.speed)

    try:
        asyncio.run(main_loop(robot, f"ws://{args.server}:{args.port}"))
    except KeyboardInterrupt:
        print("\n[SIM] Stopped.")


if __name__ == "__main__":
    main()
