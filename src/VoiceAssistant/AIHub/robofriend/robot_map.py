"""
The robot's map on the PC side: the floor plan picture and the navigation
files exported by the navigation editor (PathFollower/floorplan).

    <floorplan>/map/map.json        frame and size of the map
    <floorplan>/floorplan_map.png   picture of the floor plan (background)
    <floorplan>/nav/nav.txt         locations and paths for the robot
    <floorplan>/nav/grid.bin        coarse drivable grid (optional)
    <floorplan>/nav_project.json    the editor's project (only its age is used)

Two frames are used:
    map frame       metres, x right, y up - the frame of the floor plan
    homebase frame  millimetres, x = direction the robot faces on the
                    homebase, y = to its left - the frame of the robot's
                    pose and of nav.txt
MAPPOSE in nav.txt (the homebase in the map frame) connects the two.

No GUI code here; used by robot_tab.py and by the robot skill.
"""

import json
import math
import os


def is_junction(name):
    """Locations named "wp" + a number ("wp3") count as plain junctions of the paths, not as places to visit."""

    name = str(name).lower()

    return name.startswith("wp") and name[2:].isdigit()


def parse_nav(text):
    """
    nav.txt -> {"mappose": (x mm, y mm, heading deg) or None,
                "nodes": [{"name", "x", "y", "th" (deg or None)}],
                "edges": [{"a", "b", "pts": [(x, y), ...], "len"}],
                "guides": [((x1, y1), (x2, y2))],       (guide surfaces, version 2)
                "doors": [{"a", "b", "n", "stop", "opener", "name", "rooms"}]}      (version 3; n = the side
                          it swings to, stop = waiting distance, opener = device in skills.yaml or "",
                          name = spoken name or "", rooms = on the side of n, on the other side)
    in the homebase frame (mm). Raises ValueError for a broken file.
    """

    nodes, edges, guides, doors = [], [], [], []
    mappose = None
    version = 0
    started = ended = False
    need = 0

    for number, raw in enumerate(text.split("\n"), 1):

        line = raw.strip()
        if not line or line.startswith("#") or ended:
            continue

        parts = line.split()
        kw = parts[0]

        try:
            if need:
                if kw != "V":
                    raise ValueError("vertex expected")
                edges[-1]["pts"].append((float(parts[1]), float(parts[2])))
                need -= 1
            elif kw == "NAV":
                if parts[1] not in ("1", "2", "3"):
                    raise ValueError("unknown version")
                version = int(parts[1])
                started = True
            elif not started:
                raise ValueError("NAV header missing")
            elif kw == "GUIDE" and version >= 2:
                v = [float(p) for p in parts[1:7]]
                if len(v) != 6:
                    raise ValueError("bad guide")
                guides.append(((v[0], v[1]), (v[2], v[3])))
            elif kw == "DOOR" and version >= 3:
                v = [float(p) for p in parts[1:8]]
                if len(v) != 7:
                    raise ValueError("bad door")
                names = [t.strip() for t in " ".join(parts[8:]).split("|")] + [""] * 4
                doors.append({"a": (v[0], v[1]), "b": (v[2], v[3]), "n": (v[4], v[5]), "stop": v[6],
                              "opener": names[0], "name": names[1], "rooms": (names[2], names[3])})
            elif kw == "MAPPOSE":
                mappose = (float(parts[1]), float(parts[2]), float(parts[3]))
            elif kw == "GRID":
                pass
            elif kw == "NODE":
                if int(parts[1]) != len(nodes):
                    raise ValueError("location numbers not in order")
                nodes.append({"name": line.split(None, 5)[5], "x": float(parts[2]), "y": float(parts[3]),
                              "th": None if parts[4] == "-" else float(parts[4])})
            elif kw == "EDGE":
                a, b, n = int(parts[2]), int(parts[3]), int(parts[4])
                if not (0 <= a < len(nodes) and 0 <= b < len(nodes)) or a == b or n < 2:
                    raise ValueError("bad path")
                edges.append({"a": a, "b": b, "pts": []})
                need = n
            elif kw == "END":
                ended = True
            else:
                raise ValueError("unknown line")
        except (IndexError, ValueError) as error:
            raise ValueError(f"nav.txt line {number}: {error}") from None

    if not ended or need or not nodes:
        raise ValueError("nav.txt is incomplete")

    for e in edges:
        e["len"] = sum(math.dist(p, q) for p, q in zip(e["pts"], e["pts"][1:]))

    return {"mappose": mappose, "nodes": nodes, "edges": edges, "guides": guides, "doors": doors}


class RobotMap:
    """Floor plan and navigation files of one floorplan folder. reload() reads them again."""

    def __init__(self, folder):

        self.folder = folder
        self.nav_file = os.path.join(folder, "nav", "nav.txt")
        self.grid_file = os.path.join(folder, "nav", "grid.bin")
        self.project_file = os.path.join(folder, "nav_project.json")
        self.editor_file = os.path.join(folder, "nav_editor.py")

        self.size = None                 # (width m, height m) of the map
        self.picture = None              # (file name, (left, bottom, right, top) in metres)
        self.nav = None                  # parse_nav() result
        self.nav_txt = None              # bytes, exactly as they are uploaded
        self.grid = None                 # bytes or None
        self.error = None                # why there is no map (text)
        self.stamp = None                # file times, to notice a new export

        self.reload()

    # --------------------------------------------------------

    def _stamp(self):

        def mtime(path):
            try:
                return os.path.getmtime(path)
            except OSError:
                return None

        return (mtime(self.nav_file), mtime(self.grid_file))

    def changed_on_disk(self):
        """True after the editor exported again (call reload() then)."""

        return self._stamp() != self.stamp

    def project_newer(self):
        """True if the editor's project was saved after the last export."""

        try:
            return os.path.getmtime(self.project_file) > os.path.getmtime(self.nav_file) + 1.0
        except OSError:
            return False

    def reload(self):

        self.stamp = self._stamp()
        self.size = self.picture = self.nav = self.nav_txt = self.grid = self.error = None

        try:
            with open(os.path.join(self.folder, "map", "map.json"), encoding="utf-8") as f:
                meta = json.load(f)
            self.size = tuple(meta["frame"]["map_size_m"])
            preview = meta.get("preview_png")
            if preview and os.path.exists(os.path.join(self.folder, preview["file"])):
                self.picture = (os.path.join(self.folder, preview["file"]), tuple(preview["extent_m"]))
        except (OSError, ValueError, KeyError):
            pass                             # no floor plan: the map is drawn without a background

        try:
            with open(self.nav_file, "rb") as f:
                self.nav_txt = f.read()
            self.nav = parse_nav(self.nav_txt.decode("utf-8"))
        except OSError:
            self.error = "No exported map found. Draw locations and paths in the navigation editor and export them."
        except (ValueError, UnicodeDecodeError) as error:
            self.nav_txt = None
            self.error = f"The exported map cannot be read ({error})."

        if self.nav is not None:
            try:
                with open(self.grid_file, "rb") as f:
                    self.grid = f.read()
            except OSError:
                self.grid = None

    # --------------------------------------------------------
    # Frames
    # --------------------------------------------------------

    @property
    def has_frame(self):
        """True if robot positions can be placed on the floor plan."""

        return self.nav is not None and self.nav["mappose"] is not None

    def to_map(self, x_mm, y_mm):
        """Homebase frame (mm) -> map frame (m). Without a map: metres in the homebase frame."""

        if not self.has_frame:
            return x_mm / 1000.0, y_mm / 1000.0

        mx, my, th = self.nav["mappose"]
        c, s = math.cos(math.radians(th)), math.sin(math.radians(th))

        return (mx + c * x_mm - s * y_mm) / 1000.0, (my + s * x_mm + c * y_mm) / 1000.0

    def to_home(self, x_m, y_m):
        """Map frame (m) -> homebase frame (mm): the inverse of to_map."""

        if not self.has_frame:
            return x_m * 1000.0, y_m * 1000.0

        mx, my, th = self.nav["mappose"]
        c, s = math.cos(math.radians(th)), math.sin(math.radians(th))
        dx, dy = x_m * 1000.0 - mx, y_m * 1000.0 - my

        return c * dx + s * dy, -s * dx + c * dy

    def heading_to_map(self, th_deg):
        """Heading in the homebase frame -> heading in the map frame (degrees)."""

        return th_deg + (self.nav["mappose"][2] if self.has_frame else 0.0)

    def heading_to_home(self, th_map_deg):

        th = th_map_deg - (self.nav["mappose"][2] if self.has_frame else 0.0)

        return (th + 180.0) % 360.0 - 180.0

    # --------------------------------------------------------
    # Content
    # --------------------------------------------------------

    def names(self, junctions=True):
        """Location names, the homebase first; junctions=False leaves out the unnamed path junctions."""

        return [n["name"] for n in self.nav["nodes"] if junctions or not is_junction(n["name"])] if self.nav else []

    def node(self, name):

        for n in self.nav["nodes"] if self.nav else []:
            if n["name"].lower() == str(name).lower():
                return n

        return None

    def nearest(self, x_mm, y_mm, junctions=False):
        """(location, distance mm) nearest to a point of the homebase frame, or (None, None)."""

        best = None
        for n in self.nav["nodes"] if self.nav else []:
            if not junctions and is_junction(n["name"]):
                continue
            d = math.hypot(n["x"] - x_mm, n["y"] - y_mm)
            if best is None or d < best[1]:
                best = (n, d)

        return best or (None, None)

    def files(self):
        """The files to upload: {"nav.txt": bytes, "grid.bin": bytes}."""

        out = {}
        if self.nav_txt is not None:
            out["nav.txt"] = self.nav_txt
            if self.grid is not None:
                out["grid.bin"] = self.grid

        return out

    def check_limits(self, limits):
        """Problems that keep the robot from taking this map (list of texts, empty = fine)."""

        if self.nav is None:
            return [self.error or "No map."]

        problems = []
        nodes, edges = self.nav["nodes"], self.nav["edges"]
        verts = sum(len(e["pts"]) for e in edges)

        if len(nodes) > limits["nodes"]:
            problems.append(f"{len(nodes)} locations, the robot holds {limits['nodes']}")
        if len(edges) > limits["edges"]:
            problems.append(f"{len(edges)} paths, the robot holds {limits['edges']}")
        if verts > limits["verts"]:
            problems.append(f"{verts} path points, the robot holds {limits['verts']}")

        guides = len(self.nav.get("guides", []))
        if guides and "guides" not in limits:
            problems.append(f"{guides} guide surfaces, but the robot's firmware does not know them yet (update it)")
        elif guides > limits.get("guides", 0):
            problems.append(f"{guides} guide surfaces, the robot holds {limits['guides']}")

        doors = len(self.nav.get("doors", []))
        if doors and "doors" not in limits:
            problems.append(f"{doors} doors, but the robot's firmware does not know them yet (update it)")
        elif doors > limits.get("doors", 0):
            problems.append(f"{doors} doors, the robot holds {limits['doors']}")

        long_names = [n["name"] for n in nodes if len(n["name"].encode("utf-8")) > limits["name"]]
        if long_names:
            problems.append(f"names longer than {limits['name']} bytes: {', '.join(long_names)}")

        for name, data in self.files().items():
            if len(data) > limits["file"]:
                problems.append(f"{name} has {len(data)} bytes, the robot takes {limits['file']}")

        return problems
