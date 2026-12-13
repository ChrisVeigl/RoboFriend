"""
Data model of the navigation editor: homebase, waypoints and paths on the metric floor-plan map,
path search on the drivable grid, checks, and the export for the robot (ESP32).

Coordinates in the project file are MAP coordinates (metres, x right, y up, heading counter-clockwise
in degrees) as defined in map/map.json.  The robot export is in the HOMEBASE frame, which is the frame
the firmware's odometry uses: origin = homebase, x = direction the robot faces on the homebase,
y = to its left, millimetres.

The nav graph:
  node 0      = homebase ("home")
  node 1..n   = waypoints (named locations)
  edge        = a drivable path between two nodes (polyline, both directions)
The robot finds a route with Dijkstra over the edges and joins the edge polylines into one breadcrumb
chain, which the existing pure-pursuit follower drives.

Guide surfaces (guides.json, GuideSet below): the walls the robot corrects its position against while it
drives. They are suggested from the floor plan (guide_replay.suggest) and switched on or off in the editor;
the switched-on ones ("use": true) are exported as GUIDE lines.

Doors (also in guides.json, GuideSet.doors) are found in the plan by their swing arc. A closed door is a guide
surface as well, and the robot waits in front of it; they are exported as DOOR lines.

Only numpy and Pillow are needed.
"""
import heapq, json, math, os, re, struct, zlib
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
NAV_FORMAT_VERSION = 2          # 2: GUIDE lines; written while no door is switched on (firmware v0.7 reads it)
NAV_FORMAT_DOORS = 3            # 3: DOOR lines as well (from firmware v0.8)
GUIDES_FILE = os.path.join(HERE, 'guides.json')
MAP_DIR = os.path.join(HERE, 'map')
PLAN_SVG = os.path.join(HERE, 'floorplan.svg')

LIMITS_HEADER = os.path.join(HERE, '..', 'src', 'nav_limits.h')


def read_limits(path=LIMITS_HEADER):
    """The NAV_* limits of the firmware, read from src/nav_limits.h (the one place where they are defined)."""
    vals = {}
    with open(path, encoding='utf-8') as f:
        for line in f:
            m = re.match(r'\s*#define\s+(NAV_\w+)\s+(\d+)', line)
            if m:
                vals[m.group(1)] = int(m.group(2))
    need = ('NAV_MAX_NODES', 'NAV_MAX_EDGES', 'NAV_MAX_VERTS', 'NAV_MAX_NAME_BYTES', 'NAV_MAX_ROUTE_PTS',
            'NAV_MAX_GUIDES', 'NAV_MAX_DOORS')
    missing = [k for k in need if k not in vals]
    if missing:
        raise RuntimeError(f'{path}: missing {", ".join(missing)}')
    return vals


_LIM = read_limits()
PATH_SPACING_MM = 50                         # breadcrumb spacing of the firmware (PATH_SPACING_MM in main.cpp)
MAX_NODES = _LIM['NAV_MAX_NODES']            # home included
MAX_EDGES = _LIM['NAV_MAX_EDGES']
MAX_VERTS = _LIM['NAV_MAX_VERTS']            # polyline vertices of all edges together
MAX_NAME_BYTES = _LIM['NAV_MAX_NAME_BYTES']
MAX_ROUTE_M = _LIM['NAV_MAX_ROUTE_PTS'] * PATH_SPACING_MM / 1000.0
MAX_GUIDES = _LIM['NAV_MAX_GUIDES']
MAX_DOORS = _LIM['NAV_MAX_DOORS']
DOOR_STOP_M = 1.2            # distance at which the robot waits in front of a closed door (a leaf is 0.8 to 1 m wide)
DOOR_STOP_RANGE_M = (0.3, 2.0)
DOOR_LEAF_M = 0.05           # thickness of a door leaf (NAV_DOOR_LEAF_MM in src/nav_map.h)
MAX_OPENER_BYTES = 24        # also of a door's name


def load_guides(path=GUIDES_FILE):
    """The switched-on guide surfaces of guides.json (map frame, metres), [] if there is no such file.
    Raises ValueError for a broken file."""
    if not path or not os.path.exists(path):
        return []
    try:
        with open(path, encoding='utf-8') as f:
            items = json.load(f)['guides']
        out = []
        for g in items:
            if not g.get('use'):
                continue
            x1, y1, x2, y2, nx, ny = (float(g[k]) for k in ('x1', 'y1', 'x2', 'y2', 'nx', 'ny'))
            out.append(dict(id=g.get('id'), x1=x1, y1=y1, x2=x2, y2=y2, nx=nx, ny=ny))
        return out
    except (OSError, ValueError, KeyError, TypeError) as ex:
        raise ValueError(f'{os.path.basename(path)}: {ex}') from None


def file_crc(path):
    """CRC-32 of a file's bytes, None if it does not exist."""
    try:
        with open(path, 'rb') as f:
            return zlib.crc32(f.read())
    except OSError:
        return None


def map_is_stale(map_dir=MAP_DIR, svg=PLAN_SVG):
    """True if floorplan.svg was changed after the map (map/) was made from it, or there is no map yet."""
    meta_file = os.path.join(map_dir, 'map.json')
    if not os.path.exists(meta_file):
        return True
    if not os.path.exists(svg):
        return False
    with open(meta_file, encoding='utf-8') as f:
        meta = json.load(f)
    if 'source_crc' in meta:                         # written by generate_map.py
        return meta['source_crc'] != file_crc(svg)
    return os.path.getmtime(svg) > os.path.getmtime(meta_file)


def plan_stamp(map_dir=MAP_DIR, svg=PLAN_SVG):
    """Names the floor plan, the map and the rules the guide suggestion was made from (changes with any)."""
    return '%08x-%08x-%d' % (file_crc(svg) or 0, file_crc(os.path.join(map_dir, 'drivable.png')) or 0, SUGGEST_VERSION)


# ---------------------------------------------------------------- guide surfaces -------------------
DOOR_KEYS = ('id', 'use', 'x1', 'y1', 'x2', 'y2', 'nx', 'ny', 'stop', 'opener', 'name')
GUIDE_KEYS = ('id', 'use', 'kind', 'x1', 'y1', 'x2', 'y2', 'nx', 'ny', 'blocked')
SUGGEST_VERSION = 3          # count up when guide_replay.suggest() finds other faces: the editor then suggests again


def same_face(a, b, dist_m=0.06, overlap=0.5):
    """True if guides a and b are (nearly) the same wall face: parallel, same side, close, overlapping."""
    if a['nx'] * b['nx'] + a['ny'] * b['ny'] < 0.95:
        return False
    ux, uy = a['x2'] - a['x1'], a['y2'] - a['y1']
    La = math.hypot(ux, uy)
    Lb = math.hypot(b['x2'] - b['x1'], b['y2'] - b['y1'])
    if La < 1e-6 or Lb < 1e-6:
        return False
    ux, uy = ux / La, uy / La
    mx, my = (b['x1'] + b['x2']) / 2 - a['x1'], (b['y1'] + b['y2']) / 2 - a['y1']
    if abs(mx * -uy + my * ux) > dist_m:
        return False
    t1 = (b['x1'] - a['x1']) * ux + (b['y1'] - a['y1']) * uy
    t2 = (b['x2'] - a['x1']) * ux + (b['y2'] - a['y1']) * uy
    common = min(La, max(t1, t2)) - max(0.0, min(t1, t2))
    return common >= overlap * min(La, Lb)


def read_doors(data):
    """The doors of the parsed guides.json (none in files written before there were doors)."""
    out = []
    for d in data.get('doors', []):
        item = dict(id=int(d.get('id', len(out))), use=bool(d.get('use')))
        for k in ('x1', 'y1', 'x2', 'y2', 'nx', 'ny'):
            item[k] = float(d[k])
        item['stop'] = float(d.get('stop', DOOR_STOP_M))
        item['opener'] = str(d.get('opener') or '')
        item['name'] = str(d.get('name') or '')
        out.append(item)
    return out


def same_door(a, b, dist_m=0.15):
    """True if a and b are the same door: its middle (nearly) at the same place, swinging to the same side."""
    return (a['nx'] * b['nx'] + a['ny'] * b['ny'] > 0.95
            and math.hypot(a['x1'] + a['x2'] - b['x1'] - b['x2'], a['y1'] + a['y2'] - b['y1'] - b['y2']) / 2 <= dist_m)


def door_faces(doors):
    """Both faces of the switched-on doors as guide surfaces, marked with "door" (tighter matching limits)."""
    out = []
    for d in doors:
        if not d['use']:
            continue
        for tag, back, sign in (('a', 0.0, 1), ('b', DOOR_LEAF_M, -1)):
            ox, oy = -back * d['nx'], -back * d['ny']
            out.append(dict(id=f'D{d["id"]}{tag}', use=True, kind='door', door=True, blocked=0.0,
                            x1=d['x1'] + ox, y1=d['y1'] + oy, x2=d['x2'] + ox, y2=d['y2'] + oy,
                            nx=sign * d['nx'], ny=sign * d['ny']))
    return out


class GuideSet:
    """
    All guide surfaces of guides.json (map frame, metres): the suggested ones ("wall", "furniture") and
    the ones drawn by hand ("custom"), each switched on ("use": true) or off. "plan" names the floor
    plan the suggestion was made from (plan_stamp): when the plan changes, the editor suggests again
    and keeps the choices made for the faces that are still there (merge).
    doors: the doors of the plan. (x1, y1) = hinge, (x2, y2) = other end of the closed leaf, n = the side it
    swings to, stop = waiting distance (m), opener = device in the hub's skills.yaml that opens it ('' = none),
    name = what the robot calls it when it asks for help ('' = it names the room behind the door).
    """

    def __init__(self, path=GUIDES_FILE):
        self.path = path
        self.items = []
        self.doors = []
        self.plan = None

    @classmethod
    def load(cls, path=GUIDES_FILE):
        """The file's guides; an empty set if there is no such file. Raises ValueError for a broken file."""
        gs = cls(path)
        if not path or not os.path.exists(path):
            return gs
        try:
            with open(path, encoding='utf-8') as f:
                data = json.load(f)
            for g in data['guides']:
                item = dict(id=int(g.get('id', len(gs.items))), use=bool(g.get('use')), kind=g.get('kind', 'custom'))
                for k in ('x1', 'y1', 'x2', 'y2', 'nx', 'ny'):
                    item[k] = float(g[k])
                item['blocked'] = float(g.get('blocked', 0))
                if g.get('from'):                    # ends moved by hand: the face of the plan it was
                    item['from'] = {k: float(g['from'][k]) for k in ('x1', 'y1', 'x2', 'y2', 'nx', 'ny')}
                gs.items.append(item)
            gs.doors = read_doors(data)
            gs.plan = data.get('plan')
        except (OSError, ValueError, KeyError, TypeError) as ex:
            raise ValueError(f'{os.path.basename(path)}: {ex}') from None
        return gs

    def save(self, path=None):
        path = path or self.path
        save_guides_file(self.items, path, self.plan, self.doors)
        self.path = path

    def used(self):
        return [dict((k, g[k]) for k in ('id', 'x1', 'y1', 'x2', 'y2', 'nx', 'ny')) for g in self.items if g['use']]

    def used_doors(self):
        return [dict(d) for d in self.doors if d['use']]

    def door(self, did):
        for d in self.doors:
            if d['id'] == did:
                return d
        return None

    def get(self, gid):
        for g in self.items:
            if g['id'] == gid:
                return g
        return None

    def snapshot(self):
        return json.dumps(dict(items=self.items, doors=self.doors, plan=self.plan))

    def restore(self, snap):
        d = json.loads(snap)
        self.items, self.doors, self.plan = d['items'], d['doors'], d['plan']

    def renumber(self):
        for i, g in enumerate(self.items):
            g['id'] = i

    def add(self, x1, y1, x2, y2, nx, ny):
        """A guide drawn by hand (switched on). Returns it."""
        L = math.hypot(nx, ny) or 1.0
        g = dict(id=max([i['id'] for i in self.items] + [-1]) + 1, use=True, kind='custom',
                 x1=round(x1, 3), y1=round(y1, 3), x2=round(x2, 3), y2=round(y2, 3),
                 nx=round(nx / L, 4), ny=round(ny / L, 4), blocked=0.0)
        self.items.append(g)
        return g

    def move_end(self, gid, end, x, y, min_len_m=0.0):
        """
        Moves end 1 or 2 of a guide to (x, y); the normal stays at right angles, on the same side. A
        suggested guide becomes one drawn by hand, which remembers its face of the plan in "from", so that
        merge() does not bring that face back beside it. Returns False (unchanged) if it would get too short.
        """
        g = self.get(gid)
        new = dict(x1=g['x1'], y1=g['y1'], x2=g['x2'], y2=g['y2'])
        new[f'x{end}'], new[f'y{end}'] = round(x, 3), round(y, 3)
        dx, dy = new['x2'] - new['x1'], new['y2'] - new['y1']
        L = math.hypot(dx, dy)
        if L < max(min_len_m, 0.01):
            return False
        left = (g['x2'] - g['x1']) * g['ny'] - (g['y2'] - g['y1']) * g['nx'] >= 0     # normal to the left of 1 -> 2
        if g['kind'] != 'custom':
            g['from'] = {k: g[k] for k in ('x1', 'y1', 'x2', 'y2', 'nx', 'ny')}
            g['kind'] = 'custom'
            g['blocked'] = 0.0
        g.update(new)
        g['nx'], g['ny'] = (round(v if left else -v, 4) for v in (-dy / L, dx / L))
        return True

    def remove(self, gid):
        self.items = [g for g in self.items if g['id'] != gid]

    def merge(self, suggested, plan):
        """
        Replaces the suggested guides by a new suggestion (made from the floor plan `plan`), keeping the
        on/off choice of every face that is still there and all guides drawn or moved by hand.
        Returns dict(kept, new, gone): faces found again, new faces, faces no longer in the plan.
        """
        old = [g for g in self.items if g['kind'] != 'custom']
        custom = [g for g in self.items if g['kind'] == 'custom']
        out, new, matched = [], [], set()
        moved = [g['from'] for g in custom if g.get('from')]
        for s in suggested:
            if any(same_face(m, s) for m in moved):
                continue                             # the user moved the ends of this one: theirs counts
            s = dict(s)
            for i, o in enumerate(old):
                if i not in matched and o['kind'] == s['kind'] and same_face(o, s):
                    s['use'] = o['use']
                    matched.add(i)
                    break
            else:
                new.append(len(out))
            out.append(s)
        self.items = [{k: g.get(k, 0.0) for k in GUIDE_KEYS} for g in out] + custom
        self.renumber()
        self.plan = plan
        return dict(kept=len(out) - len(new), new=len(new), gone=len(old) - len(matched), new_ids=new)


    def merge_doors(self, suggested):
        """
        Replaces the doors by those found in the plan, keeping the choices (on/off, stop, opener, name) made for the
        ones that are still there. Returns dict(kept, new, gone, new_ids).
        """
        left, out, new = list(self.doors), [], []
        for s in suggested:
            s = dict(s, id=len(out))
            old = next((d for d in left if same_door(d, s)), None)
            if old:
                left.remove(old)
                s.update(use=old['use'], stop=old['stop'], opener=old['opener'], name=old['name'])
            else:
                new.append(s['id'])
            out.append(s)
        self.doors = out
        return dict(kept=len(out) - len(new), new=len(new), gone=len(left), new_ids=new)


def save_guides_file(items, path, plan=None, doors=()):
    """Writes guides.json: one guide or door per line, so a diff shows what changed."""
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write('{\n "version": 1,\n "frame": "map frame of map/map.json, metres; n = normal into the room",\n')
        if plan:
            f.write(f' "plan": {json.dumps(plan)},\n')
        f.write(' "guides": [\n')
        f.write(',\n'.join('  ' + json.dumps({k: g[k] for k in GUIDE_KEYS + ('from',) if k in g}) for g in items))
        f.write('\n ]')
        if doors:
            f.write(',\n "doors": [\n')
            f.write(',\n'.join('  ' + json.dumps({k: d[k] for k in DOOR_KEYS}, ensure_ascii=False) for d in doors))
            f.write('\n ]')
        f.write('\n}\n')


# ---------------------------------------------------------------- map ------------------------------
class NavMap:
    """The generated map: drivable mask (robot centre), occupancy, rooms and the frame definition."""

    def __init__(self, map_dir=os.path.join(HERE, 'map')):
        self.dir = map_dir
        with open(os.path.join(map_dir, 'map.json'), encoding='utf-8') as f:
            self.meta = json.load(f)
        self.res = self.meta['grid']['resolution_m']
        self.drivable = np.array(Image.open(os.path.join(map_dir, 'drivable.png'))) > 127
        self.occupancy = np.array(Image.open(os.path.join(map_dir, 'occupancy.pgm')))
        self.rooms_img = np.array(Image.open(os.path.join(map_dir, 'rooms.png')))
        self.H, self.W = self.drivable.shape
        self.rooms = {r['id']: r for r in self.meta['rooms']}
        self._coarse = None

    # metres <-> grid cell (row 0 = top = max y)
    def cell(self, x, y):
        return int(math.floor(x / self.res)), self.H - 1 - int(math.floor(y / self.res))

    def xy(self, col, row):
        return (col + 0.5) * self.res, (self.H - 1 - row + 0.5) * self.res

    def inside(self, col, row):
        return 0 <= col < self.W and 0 <= row < self.H

    def is_drivable(self, x, y):
        c, r = self.cell(x, y)
        return self.inside(c, r) and bool(self.drivable[r, c])

    def room_at(self, x, y):
        c, r = self.cell(x, y)
        if not self.inside(c, r):
            return None
        rid = int(self.rooms_img[r, c])
        return self.rooms.get(rid, {}).get('name') if rid else None

    AXIS_DIRS = {'left': (-1, 0), 'right': (1, 0), 'below': (0, -1), 'above': (0, 1)}

    def obstacle_face(self, x, y, direction):
        """Looks from (x, y) straight along a plan axis ('left', 'right', 'below', 'above') and returns the
        coordinate of the first face of a wall or piece of furniture (x for left/right, y for below/above),
        i.e. the edge of the first grid cell that is not free floor.  None if (x, y) is not on free floor
        or nothing is in that direction.  Accurate to one grid cell (2 cm)."""
        dc, dy = self.AXIS_DIRS[direction]
        dr = -dy                                     # row 0 is the top of the grid
        c, r = self.cell(x, y)
        if not self.inside(c, r) or self.occupancy[r, c] != 254:
            return None
        while True:
            c += dc; r += dr
            if not self.inside(c, r):
                return None
            if self.occupancy[r, c] != 254:
                if direction == 'left':
                    return (c + 1) * self.res
                if direction == 'right':
                    return c * self.res
                if direction == 'above':
                    return (self.H - 1 - r) * self.res
                return (self.H - r) * self.res

    def segment_ok(self, p, q, mask=None):
        """True if the straight line p-q stays on the mask (default: drivable)."""
        mask = self.drivable if mask is None else mask
        d = math.hypot(q[0] - p[0], q[1] - p[1])
        n = max(2, int(d / (self.res * 0.5)) + 1)
        for t in np.linspace(0, 1, n):
            c, r = self.cell(p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t)
            if not self.inside(c, r) or not mask[r, c]:
                return False
        return True

    # ---- path search ------------------------------------------------------------------------------
    COARSE = 3   # A* runs on cells of COARSE x COARSE grid cells (6 cm)

    def _coarse_grid(self):
        if self._coarse is None:
            k = self.COARSE
            h, w = self.H // k, self.W // k
            d = self.drivable[:h * k, :w * k].reshape(h, k, w, k)
            free = d.all(axis=(1, 3))                       # conservative: every fine cell drivable
            # cost: prefer the middle of free space (cells near the edge cost more)
            near1 = ~_erode(free, 1); near2 = ~_erode(free, 3); near3 = ~_erode(free, 6)
            cost = 1.0 + 4.0 * near1 + 1.5 * near2 + 0.5 * near3
            # slightly eroded mask for straightening: keeps a margin where there is room
            comfy = _erode(self.drivable, int(round(0.06 / self.res)))
            self._coarse = (free, cost.astype(np.float32), comfy)
        return self._coarse

    def plan(self, a, b):
        """Shortest comfortable path from a to b (metres). Returns the list of vertices or None."""
        free, cost, comfy = self._coarse_grid()
        k = self.COARSE
        h, w = free.shape

        def to_cc(p):
            c, r = self.cell(*p)
            return min(w - 1, max(0, c // k)), min(h - 1, max(0, r // k))

        def nearest_free(cc):
            c0, r0 = cc
            if free[r0, c0]:
                return cc
            for rad in range(1, 15):
                best = None
                for dr in range(-rad, rad + 1):
                    for dc in range(-rad, rad + 1):
                        c, r = c0 + dc, r0 + dr
                        if 0 <= c < w and 0 <= r < h and free[r, c]:
                            dd = dc * dc + dr * dr
                            if best is None or dd < best[0]:
                                best = (dd, (c, r))
                if best:
                    return best[1]
            return None

        s, g = nearest_free(to_cc(a)), nearest_free(to_cc(b))
        if s is None or g is None:
            return None
        D2 = math.sqrt(2)
        nb = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, D2), (1, -1, D2), (-1, 1, D2), (-1, -1, D2)]
        dist = {s: 0.0}; prev = {}; openq = [(0.0, s)]
        gx, gy = g
        while openq:
            f, u = heapq.heappop(openq)
            if u == g:
                break
            du = dist[u]
            if f - math.hypot(u[0] - gx, u[1] - gy) > du + 1e-9:
                continue
            for dc, dr, step in nb:
                c, r = u[0] + dc, u[1] + dr
                if not (0 <= c < w and 0 <= r < h) or not free[r, c]:
                    continue
                if dc and dr and not (free[u[1], c] and free[r, u[0]]):
                    continue                                  # no corner cutting
                nd = du + step * 0.5 * (cost[r, c] + cost[u[1], u[0]])
                v = (c, r)
                if nd < dist.get(v, 1e18):
                    dist[v] = nd; prev[v] = u
                    heapq.heappush(openq, (nd + math.hypot(c - gx, r - gy), v))
        if g not in dist:
            return None
        cells = [g]
        while cells[-1] != s:
            cells.append(prev[cells[-1]])
        cells.reverse()
        pts = [self.xy(c * k + k / 2 - 0.5, r * k + k / 2 - 0.5) for c, r in cells]
        pts = [tuple(a)] + pts[1:-1] + [tuple(b)]
        return self.straighten(pts, comfy)

    def straighten(self, pts, mask=None):
        """Remove vertices where a straight line is possible (string pulling)."""
        if len(pts) <= 2:
            return list(pts)
        out = [pts[0]]; i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self.segment_ok(pts[i], pts[j], mask):
                j -= 1                                        # worst case: the next A* cell
            out.append(pts[j]); i = j
        # drop tiny hops (< 20 cm) where the shortcut is drivable, e.g. a bend right next to a location
        k = 1
        while k < len(out) - 1:
            short = min(math.dist(out[k - 1], out[k]), math.dist(out[k], out[k + 1])) < 0.2
            if short and self.segment_ok(out[k - 1], out[k + 1]):
                del out[k]
            else:
                k += 1
        return out


def _erode(m, r):
    """Binary erosion with an (approximate) disc of radius r cells."""
    m = m.copy()
    for i in range(int(r)):
        s = m.copy()
        s[1:] &= m[:-1]; s[:-1] &= m[1:]; s[:, 1:] &= m[:, :-1]; s[:, :-1] &= m[:, 1:]
        if i % 3 != 2:
            s[1:, 1:] &= m[:-1, :-1]; s[:-1, :-1] &= m[1:, 1:]; s[1:, :-1] &= m[:-1, 1:]; s[:-1, 1:] &= m[1:, :-1]
        m = s
    return m


# ---------------------------------------------------------------- project ----------------------------
def polyline_length(pts):
    return sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(pts, pts[1:]))


class Project:
    """Homebase, waypoints and paths in map coordinates (metres, degrees)."""

    def __init__(self):
        self.home = None            # dict(x, y, th_deg)
        self.waypoints = []         # dict(id, name, x, y, th_deg or None)
        self.paths = []             # dict(id, a, b, via=[[x, y], ...])   a, b = node ids (0 = home)
        self.path = None            # file name
        self.guides_file = GUIDES_FILE  # guide surfaces exported with the map (None = none) ...
        self.guide_set = None           # ... unless the editor holds them (GuideSet, maybe not saved yet)

    # ---- nodes ----
    def node(self, nid):
        if nid == 0:
            return None if self.home is None else dict(id=0, name='home', **self.home)
        for w in self.waypoints:
            if w['id'] == nid:
                return w
        return None

    def nodes(self):
        out = [self.node(0)] if self.home else []
        return out + list(self.waypoints)

    def next_id(self, items):
        return max([i['id'] for i in items] + [0]) + 1

    def add_waypoint(self, name, x, y, th_deg=None):
        w = dict(id=self.next_id(self.waypoints), name=name, x=x, y=y, th_deg=th_deg)
        self.waypoints.append(w)
        return w

    def delete_node(self, nid):
        if nid == 0:
            self.home = None
        else:
            self.waypoints = [w for w in self.waypoints if w['id'] != nid]
        self.paths = [p for p in self.paths if nid not in (p['a'], p['b'])]

    def add_path(self, a, b, via):
        p = dict(id=self.next_id(self.paths), a=a, b=b, via=[list(v) for v in via])
        self.paths.append(p)
        return p

    def path_points(self, p):
        na, nb = self.node(p['a']), self.node(p['b'])
        if na is None or nb is None:
            return []
        return [(na['x'], na['y'])] + [tuple(v) for v in p['via']] + [(nb['x'], nb['y'])]

    # ---- checks ----
    def used_guides(self):
        """The switched-on guide surfaces exported with the map. Raises ValueError for a broken file."""
        if self.guide_set is not None:
            return self.guide_set.used()
        return load_guides(self.guides_file)

    def used_doors(self):
        """The switched-on doors exported with the map. Raises ValueError for a broken file."""
        if self.guide_set is not None:
            return self.guide_set.used_doors()
        return GuideSet.load(self.guides_file).used_doors()

    def check(self, nav_map):
        """List of (level, text) problems. level = 'error' blocks the export, 'warn' does not."""
        msgs = []
        if self.home is None:
            msgs.append(('error', 'No homebase set.'))
        names = set()
        for n in self.nodes():
            nb = len(n['name'].encode('utf-8'))
            if nb == 0 or nb > MAX_NAME_BYTES:
                msgs.append(('error', f'Name "{n["name"]}" must be 1..{MAX_NAME_BYTES} bytes (UTF-8).'))
            if n['name'].lower() in names:
                msgs.append(('error', f'Name "{n["name"]}" is used twice.'))
            names.add(n['name'].lower())
            if any(ch in n['name'] for ch in '\n\r\t'):
                msgs.append(('error', f'Name "{n["name"]}" contains a tab or line break.'))
            if not nav_map.is_drivable(n['x'], n['y']):
                msgs.append(('warn', f'"{n["name"]}" is not on the drivable area.'))
        if len(self.nodes()) > MAX_NODES:
            msgs.append(('error', f'{len(self.nodes())} locations (home included); the robot holds {MAX_NODES}.'))
        if len(self.paths) > MAX_EDGES:
            msgs.append(('error', f'{len(self.paths)} paths; the robot holds {MAX_EDGES}.'))
        try:
            guides, doors = self.used_guides(), self.used_doors()
        except ValueError as ex:
            guides, doors = [], []
            msgs.append(('error', f'Guide surfaces: {ex}'))
        if len(guides) > MAX_GUIDES:
            msgs.append(('error', f'{len(guides)} guide walls switched on; the robot holds {MAX_GUIDES}.'))
        for g in guides:
            L = math.hypot(g['x2'] - g['x1'], g['y2'] - g['y1'])
            ux, uy = ((g['x2'] - g['x1']) / L, (g['y2'] - g['y1']) / L) if L else (0, 0)
            if L < 0.1 or abs(ux * g['nx'] + uy * g['ny']) > 0.2 or not 0.5 < math.hypot(g['nx'], g['ny']) < 1.5:
                msgs.append(('error', f'Guide wall {g["id"]}: shorter than 10 cm, or its normal n is not '
                                      f'a unit vector at right angles to it.'))
        if len(doors) > MAX_DOORS:
            msgs.append(('error', f'{len(doors)} doors switched on; the robot holds {MAX_DOORS}.'))
        for d in doors:
            lo, hi = DOOR_STOP_RANGE_M
            if not lo <= d['stop'] <= hi:
                msgs.append(('error', f'Door D{d["id"]}: the stop distance must be {lo * 100:.0f} to {hi * 100:.0f} cm.'))
            for what, text in (('name', d['name']), ('opener', d['opener'])):
                if len(text.encode('utf-8')) > MAX_OPENER_BYTES or any(ch in text for ch in '|\n\r\t'):
                    msgs.append(('error', f'Door D{d["id"]}: the {what} has more than {MAX_OPENER_BYTES} bytes, '
                                          'a line break or a "|".'))
        nverts = sum(len(p['via']) + 2 for p in self.paths)
        if nverts > MAX_VERTS:
            msgs.append(('error', f'{nverts} path vertices; the robot holds {MAX_VERTS}. Straighten some paths.'))
        for p in self.paths:
            pts = self.path_points(p)
            bad = [i for i in range(len(pts) - 1) if not nav_map.segment_ok(pts[i], pts[i + 1])]
            if bad:
                msgs.append(('warn', f'{self.path_label(p)}: {len(bad)} segment(s) leave the drivable area.'))
        # reachability from home
        if self.home is not None:
            seen = {0}; todo = [0]
            while todo:
                u = todo.pop()
                for p in self.paths:
                    for x, y in ((p['a'], p['b']), (p['b'], p['a'])):
                        if x == u and y not in seen:
                            seen.add(y); todo.append(y)
            for w in self.waypoints:
                if w['id'] not in seen:
                    msgs.append(('warn', f'"{w["name"]}" has no path connection to home.'))
        return msgs

    def path_label(self, p):
        na, nb = self.node(p['a']), self.node(p['b'])
        return f'Path {p["id"]} ({na["name"] if na else "?"} – {nb["name"] if nb else "?"})'

    # ---- routes (same algorithm as the firmware, for checking in the editor) ----
    def route(self, a, b):
        """Dijkstra over the paths; returns (length_m, [points]) or None."""
        dist = {a: 0.0}; prev = {}; q = [(0.0, a)]
        while q:
            d, u = heapq.heappop(q)
            if u == b:
                break
            if d > dist[u]:
                continue
            for p in self.paths:
                for x, y, rev in ((p['a'], p['b'], False), (p['b'], p['a'], True)):
                    if x != u:
                        continue
                    nd = d + polyline_length(self.path_points(p))
                    if nd < dist.get(y, 1e18):
                        dist[y] = nd; prev[y] = (u, p, rev); heapq.heappush(q, (nd, y))
        if b not in dist:
            return None
        pts = []; v = b; chain = []
        while v != a:
            u, p, rev = prev[v]; chain.append((p, rev)); v = u
        for p, rev in reversed(chain):
            seg = self.path_points(p)
            seg = seg[::-1] if rev else seg
            pts += seg if not pts else seg[1:]
        return dist[b], pts

    # ---- file I/O ----
    def to_json(self):
        return dict(format='robofriend-nav-project', version=NAV_FORMAT_VERSION,
                    map='map/map.json', frame='map (metres, x right, y up, heading CCW in degrees)',
                    home=self.home, waypoints=self.waypoints, paths=self.paths)

    def save(self, path):
        with open(path, 'w', encoding='utf-8', newline='\n') as f:
            json.dump(self.to_json(), f, indent=2, ensure_ascii=False)
        self.path = path

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8') as f:
            d = json.load(f)
        if d.get('format') != 'robofriend-nav-project':
            raise ValueError('not a navigation project file')
        p = cls()
        p.home = d.get('home'); p.waypoints = d.get('waypoints', []); p.paths = d.get('paths', [])
        p.path = path
        return p

    def snapshot(self):
        return json.dumps(self.to_json())

    def restore(self, snap):
        d = json.loads(snap)
        self.home = d['home']; self.waypoints = d['waypoints']; self.paths = d['paths']

    # ---- export for the robot ----
    def to_home(self, x, y):
        """Map metres -> homebase frame millimetres."""
        h = self.home; t = math.radians(h['th_deg'])
        dx, dy = x - h['x'], y - h['y']
        return (1000 * (math.cos(t) * dx + math.sin(t) * dy), 1000 * (-math.sin(t) * dx + math.cos(t) * dy))

    def export_robot(self, nav_map, out_dir, with_grid=True, grid_res_m=0.10):
        """Write nav.txt (and grid.bin) for the robot. Returns the list of written files.
        The switched-on guide surfaces (used_guides) go into nav.txt as GUIDE lines."""
        errors = [m for lvl, m in self.check(nav_map) if lvl == 'error']
        if errors:
            raise ValueError('\n'.join(errors))
        os.makedirs(out_dir, exist_ok=True)
        h = self.home
        ids = {0: 0}
        for i, w in enumerate(self.waypoints, 1):
            ids[w['id']] = i                                  # dense node numbers 0..n
        doors = self.used_doors()
        lines = ['# RoboFriend navigation map - written by nav_editor.py, do not edit by hand',
                 '# Frame: homebase. x = direction the robot faces on the homebase, y = to its left.',
                 '# Units: millimetres, headings in degrees counter-clockwise ("-" = no heading).',
                 '# NODE <id> <x> <y> <heading> <name>      id 0 = homebase',
                 '# EDGE <id> <from> <to> <n>  followed by n lines "V <x> <y>" (from and to included)',
                 '# GUIDE <x1> <y1> <x2> <y2> <nx> <ny>  wall face for the pose fix, unit normal into the room',
                 *(['# DOOR <x1> <y1> <x2> <y2> <nx> <ny> <stop> <opener>|<name>|<room>|<room>  closed leaf, normal to the '
                    'side it swings to; for the hub: opener, spoken name, rooms on the swing side and behind']
                   if doors else []),
                 f'NAV {NAV_FORMAT_DOORS if doors else NAV_FORMAT_VERSION}',
                 'MAPPOSE %.0f %.0f %.2f' % (h['x'] * 1000, h['y'] * 1000, h['th_deg'])]
        lines.append('NODE 0 0 0 0 home')
        for w in self.waypoints:
            x, y = self.to_home(w['x'], w['y'])
            th = '-' if w.get('th_deg') is None else '%.1f' % _wrap_deg(w['th_deg'] - h['th_deg'])
            lines.append('NODE %d %.0f %.0f %s %s' % (ids[w['id']], x, y, th, w['name']))
        for k, p in enumerate(self.paths):
            pts = self.path_points(p)
            lines.append('EDGE %d %d %d %d' % (k, ids[p['a']], ids[p['b']], len(pts)))
            for x, y in pts:
                lines.append('V %.0f %.0f' % self.to_home(x, y))
        t = math.radians(h['th_deg'])
        for g in self.used_guides():
            nx = math.cos(t) * g['nx'] + math.sin(t) * g['ny']            # direction: rotate only
            ny = -math.sin(t) * g['nx'] + math.cos(t) * g['ny']
            lines.append('GUIDE %.0f %.0f %.0f %.0f %.4f %.4f' % (*self.to_home(g['x1'], g['y1']),
                                                                 *self.to_home(g['x2'], g['y2']), nx, ny))
        for d in doors:
            nx = math.cos(t) * d['nx'] + math.sin(t) * d['ny']
            ny = -math.sin(t) * d['nx'] + math.cos(t) * d['ny']
            rooms = [_short(nav_map.room_at((d['x1'] + d['x2']) / 2 + k * d['nx'], (d['y1'] + d['y2']) / 2 + k * d['ny']))
                     for k in (0.4, -0.45)]
            lines.append('DOOR %.0f %.0f %.0f %.0f %.4f %.4f %.0f %s' % (
                *self.to_home(d['x1'], d['y1']), *self.to_home(d['x2'], d['y2']), nx, ny, d['stop'] * 1000,
                '|'.join([d['opener'], d['name']] + rooms)))
        written = []
        if with_grid:
            gfile = self.export_grid(nav_map, os.path.join(out_dir, 'grid.bin'), grid_res_m)
            lines.append('GRID grid.bin')
            written.append(gfile)
        lines.append('END')
        fn = os.path.join(out_dir, 'nav.txt')
        with open(fn, 'w', encoding='utf-8', newline='\n') as f:
            f.write('\n'.join(lines) + '\n')
        return [fn] + written

    def export_grid(self, nav_map, fn, res_m):
        """Coarse drivable grid in MAP coordinates, 1 bit per cell (1 = at least half of the cell is
        drivable for the robot centre).
        Header, 16 bytes little endian: 'NAVG', u16 version (1), u16 width, u16 height, u16 cell size mm,
        u32 reserved (0).  Then height rows of ceil(width / 8) bytes; row 0 is the bottom row (y = 0),
        bit 0 of a byte is the leftmost cell.  Cell (col, row) covers x = col*res .. (col+1)*res in the
        map frame; MAPPOSE in nav.txt gives the homebase in this frame."""
        k = max(1, int(res_m / nav_map.res + 0.5))
        h, w = nav_map.H // k, nav_map.W // k
        d = nav_map.drivable[nav_map.H - h * k:, :w * k]          # keep the bottom-left corner at (0, 0)
        free = (d.reshape(h, k, w, k).mean(axis=(1, 3)) >= 0.5)[::-1]   # majority drivable; row 0 = bottom
        bits = np.packbits(free.astype(np.uint8), axis=1, bitorder='little')
        with open(fn, 'wb') as f:
            f.write(b'NAVG' + struct.pack('<HHHHI', 1, w, h, int(round(k * nav_map.res * 1000)), 0))
            f.write(bits.tobytes())
        return fn


def _short(room, max_bytes=32):
    """A room name for a line of nav.txt: one line, no "|", not too long."""
    text = ' '.join((room or '').replace('|', ' ').split())
    return text.encode('utf-8')[:max_bytes].decode('utf-8', 'ignore').strip()


def _wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0
