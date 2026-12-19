#!/usr/bin/env python3
"""
Lays what the robot's distance sensor has seen over the floor plan, to correct the plan.

    python3 scan_overlay.py                      # all recordings in recordings/
    python3 scan_overlay.py recordings/tof_20261207_101500.jsonl ...
    python3 scan_overlay.py --max-drive 8        # only the first 8 m of every recording (less drift)
    python3 scan_overlay.py --install            # once: add the layer "ROBOT SCAN" to floorplan.svg
    python3 scan_overlay.py --uninstall          # remove that layer again

The recordings are made in the Robot tab of the voice assistant ("Start recording", see
../../AIHub/Readme.md, section 4.5). This script combines them and writes

    map/scan_overlay.png    transparent picture in the frame of the map: what was seen, and where the
                            plan and the sensor disagree. floorplan.svg shows it in the locked layer
                            "ROBOT SCAN" (after --install), so the plan can be corrected in Inkscape
                            right on top of the points.
    map/scan_preview.png    the same on top of floorplan_map.png, to look at without Inkscape
    map/scan_report.json    the places where plan and sensor disagree (also printed)

Colours:
    red       seen at wall height (10 cm above the floor and more); pale if only one recording saw
              it and another one looked past that place (it was moved meanwhile)
    orange    low objects (4 to 10 cm)
    magenta   UNKNOWN: something stands where the plan shows free floor
    blue      SEEN THROUGH: the plan shows a wall or furniture, but the sensor looked through it
    grey line the way of the robot

The points are placed with the position the robot believed it had. That position drifts: a few
centimetres near the homebase, 20 to 30 cm after 10 to 15 m. Use short drives (--max-drive) and
several recordings before moving something in the plan. Tables are normally "seen through": the
sensor sits low and looks under the table top between the legs.

Needs numpy and Pillow, like generate_map.py. The map (map/) and the exported navigation files
(nav/nav.txt, for the place of the homebase) must exist.
"""

import argparse
import glob
import json
import math
import os
import re
import sys
import zlib

import numpy as np
from PIL import Image, ImageDraw

import generate_map as gm

HERE = os.path.dirname(os.path.abspath(__file__))
REC_DIR = os.path.join(HERE, 'recordings')
MAP_DIR = os.path.join(HERE, 'map')
NAV_FILE = os.path.join(HERE, 'nav', 'nav.txt')
OVERLAY = os.path.join(MAP_DIR, 'scan_overlay.png')
PREVIEW = os.path.join(MAP_DIR, 'scan_preview.png')
REPORT = os.path.join(MAP_DIR, 'scan_report.json')

LAYER_ID = 'robot-scan'
LAYER_LABEL = 'ROBOT SCAN (sensor recordings, scan_overlay.py)'

VALID = 5                    # zone status of a good measurement
LOW_Z_MM = 40                # below: the floor
WALL_Z_MM = 100              # from here on: wall or furniture
MAX_RANGE_MM = 3500
SENSOR_X_MM = 45             # the sensor sits about this far in front of the axle centre
SIDE_SENSOR_MM = {'right': (45, -200), 'left': (45, 200)}   # side sensors (TOF_RIGHT_* / TOF_LEFT_* in main.cpp)

TOLERANCE_M = 0.15           # a point this near to something drawn belongs to it (drift, line width)
MIN_UNKNOWN_CELLS = 12       # smaller groups of unknown points are noise
RAY_END_GAP_M = 0.25         # the last part of a ray is not counted as "seen through" (it ends at the object)
COVER_GAP_M = 0.10           # a ray this near has "looked at" a place
MIN_THROUGH_RAYS = 4         # rays that must cross a drawn cell before it counts as seen through
MIN_THROUGH_CELLS = 25

COLORS = {'wall': (198, 40, 40), 'low': (245, 124, 0), 'unknown': (216, 0, 200), 'through': (25, 100, 220),
          'track': (70, 80, 90)}


# ---------------------------------------------------------------- input -----------------------------
def read_mappose():
    """Homebase in the map frame (m, m, rad) and the CRC of nav.txt (the recordings name the map they used)."""
    with open(NAV_FILE, 'rb') as f:
        data = f.read()
    m = re.search(r'^MAPPOSE\s+(\S+)\s+(\S+)\s+(\S+)', data.decode('utf-8'), re.M)
    if not m:
        raise SystemExit('nav/nav.txt has no MAPPOSE line: export the map again with nav_editor.py')
    return float(m.group(1)) / 1000, float(m.group(2)) / 1000, math.radians(float(m.group(3))), zlib.crc32(data)


def old_geometry(head):
    """
    Reason to skip a recording of a real robot with firmware before 0.8.2, or None. That firmware took the sensor's
    distance as the length of the ray, but it is perpendicular to the sensor: walls at the side are up to 13 % too near.
    """
    m = re.match(r'(\d+)\.(\d+)\.(\d+)$', str(head.get('firmware') or ''))      # "0.8.0-sim": simulated, not affected
    if m and tuple(map(int, m.groups())) < (0, 8, 2):
        return f'firmware {head["firmware"]} placed the sensor points wrongly (fixed in 0.8.2); record the drive again'
    return None


def read_recording(path, max_drive_m=0.0):
    """
    Recording file (written by ../../AIHub/robofriend/robot_recording.py) ->
    (header, track [(x, y)] mm, points array [x, y, z, sensor x, sensor y] mm in the homebase frame).
    """
    track, pts = [], []
    driven = 0.0
    with open(path, encoding='utf-8') as f:
        try:
            head = json.loads(f.readline())
        except ValueError:
            head = None
        if not isinstance(head, dict) or head.get('type') != 'tofrec':
            raise ValueError('not a sensor recording')
        for line in f:
            try:
                fr = json.loads(line)
                x, y, th, zones = fr['x'], fr['y'], math.radians(fr['th']), fr['z']
            except (ValueError, KeyError, TypeError):
                continue                                   # a line cut off at the end
            side = fr.get('k')                             # a side sensor (firmware 0.9.0): 'right' / 'left'
            if track and not side:
                driven += math.hypot(x - track[-1][0], y - track[-1][1])
            if max_drive_m and driven > max_drive_m * 1000:
                break
            if not side:
                track.append((x, y))
            c, s = math.cos(th), math.sin(th)
            ox, oy = SIDE_SENSOR_MM.get(side, (SENSOR_X_MM, 0.0)) if side else (SENSOR_X_MM, 0.0)
            sx, sy = x + c * ox - s * oy, y + s * ox + c * oy
            for _, status, zx, zy, zz in zones:
                if status == VALID and zz >= LOW_Z_MM and math.hypot(zx, zy) <= MAX_RANGE_MM:
                    pts.append((x + c * zx - s * zy, y + s * zx + c * zy, zz, sx, sy))
    return head, track, np.array(pts, dtype=float).reshape(-1, 5)


# ---------------------------------------------------------------- the overlay -----------------------
class Overlay:
    def __init__(self):
        with open(os.path.join(MAP_DIR, 'map.json'), encoding='utf-8') as f:
            self.meta = json.load(f)
        self.res = self.meta['grid']['resolution_m']
        self.g = gm.Grid(self.res)
        self.W, self.H = self.g.W, self.g.H
        occ = np.array(Image.open(os.path.join(MAP_DIR, 'occupancy.pgm')))
        if occ.shape != (self.H, self.W):
            raise SystemExit('map/occupancy.pgm does not fit map/map.json: run generate_map.py again')
        self.drawn = occ == 0                              # wall or furniture in the plan
        self.free = occ == 254
        self.rooms = np.array(Image.open(os.path.join(MAP_DIR, 'rooms.png')))
        self.room_names = {r['id']: r['name'] for r in self.meta.get('rooms', [])}
        self.mx, self.my, self.mth, self.nav_crc = read_mappose()

        self.wall = np.zeros((self.H, self.W), np.uint16)    # in how many recordings a cell was seen at wall height
        self.low = np.zeros((self.H, self.W), np.uint16)
        self.covered = np.zeros((self.H, self.W), np.uint16)  # in how many recordings a ray crossed the cell
        self.through = np.zeros((self.H, self.W), np.uint32)  # rays that crossed a drawn cell
        self.tracks = []
        self.used = []

    def to_cells(self, x_mm, y_mm):
        """Homebase frame (mm, arrays) -> grid (column, row) as floats."""
        c, s = math.cos(self.mth), math.sin(self.mth)
        X = self.mx + (c * x_mm - s * y_mm) / 1000.0
        Y = self.my + (s * x_mm + c * y_mm) / 1000.0
        return X / self.res, self.H - Y / self.res

    def inside(self, col, row):
        return (col >= 0) & (col < self.W) & (row >= 0) & (row < self.H)

    def add(self, name, track, pts):
        seen_wall = np.zeros((self.H, self.W), bool)
        seen_low = np.zeros((self.H, self.W), bool)
        crossed = np.zeros((self.H, self.W), bool)

        if len(pts):
            col, row = self.to_cells(pts[:, 0], pts[:, 1])
            scol, srow = self.to_cells(pts[:, 3], pts[:, 4])
            ok = self.inside(col, row)
            ci, ri = col[ok].astype(int), row[ok].astype(int)
            is_wall = pts[ok, 2] >= WALL_Z_MM
            seen_wall[ri[is_wall], ci[is_wall]] = True
            seen_low[ri[~is_wall], ci[~is_wall]] = True

            # Rays of the wall-height points: which cells did the sensor look across?
            w = pts[:, 2] >= WALL_Z_MM
            col, row, scol, srow = col[w], row[w], scol[w], srow[w]
            length = np.hypot(col - scol, row - srow)
            usable = length - RAY_END_GAP_M / self.res
            step = 0
            while True:
                live = usable > step
                if not live.any():
                    break
                t = step / np.maximum(length[live], 1e-6)
                c = (scol[live] + (col[live] - scol[live]) * t).astype(int)
                r = (srow[live] + (row[live] - srow[live]) * t).astype(int)
                ok = self.inside(c, r)
                c, r = c[ok], r[ok]
                crossed[r, c] = True
                hit = self.drawn[r, c]
                np.add.at(self.through, (r[hit], c[hit]), 1)
                step += 1

        self.wall += seen_wall
        self.low += seen_low & ~seen_wall
        # The rays are 5.6 degrees apart: a place counts as looked at if a ray passed within 10 cm of it.
        self.covered += gm.dilate(crossed | seen_wall | seen_low, max(1, int(round(COVER_GAP_M / self.res))))
        self.tracks.append(track)
        self.used.append(name)

    # ---- where plan and sensor disagree ----
    def clusters(self, mask, min_cells, grow):
        """Groups of cells (joined over small gaps) -> [{"x_m", "y_m", "size_m", "cells", "room"}], largest first."""
        joined = gm.dilate(mask, grow) if grow else mask
        lab = np.zeros(mask.shape, np.int32)
        out = []
        n = 0
        for r, c in zip(*np.nonzero(joined)):
            if lab[r, c]:
                continue
            n += 1
            stack = [(r, c)]
            lab[r, c] = n
            members = []
            while stack:
                y, x = stack.pop()
                if mask[y, x]:
                    members.append((y, x))
                for yy, xx in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
                    if 0 <= yy < self.H and 0 <= xx < self.W and joined[yy, xx] and not lab[yy, xx]:
                        lab[yy, xx] = n
                        stack.append((yy, xx))
            if len(members) < min_cells:
                continue
            ys = np.array([m[0] for m in members]); xs = np.array([m[1] for m in members])
            cy, cx = int(round(ys.mean())), int(round(xs.mean()))
            room = self.room_names.get(int(self.rooms[min(cy, self.H - 1), min(cx, self.W - 1)]), '')
            out.append(dict(x_m=round((xs.mean() + 0.5) * self.res, 2), y_m=round((self.H - ys.mean() - 0.5) * self.res, 2),
                            size_m=[round((xs.max() - xs.min() + 1) * self.res, 2), round((ys.max() - ys.min() + 1) * self.res, 2)],
                            cells=len(members), room=room))
        return sorted(out, key=lambda d: -d['cells'])

    def differences(self, tolerance_m):
        tol = max(1, int(round(tolerance_m / self.res)))
        near_drawn = gm.dilate(self.drawn, tol)
        unknown = (self.wall > 0) & self.free & ~near_drawn
        through = self.drawn & (self.through >= MIN_THROUGH_RAYS)
        grow = max(1, int(round(0.10 / self.res)))
        return unknown, through, self.clusters(unknown, MIN_UNKNOWN_CELLS, grow), \
            self.clusters(through, MIN_THROUGH_CELLS, grow)

    # ---- pictures ----
    def render(self, unknown, through):
        img = np.zeros((self.H, self.W, 4), np.uint8)

        def paint(mask, color, alpha):
            mask = gm.dilate(mask, 1)                      # 3 x 3 cells: visible when the whole plan is shown
            img[mask, 0], img[mask, 1], img[mask, 2] = color
            img[mask, 3] = np.maximum(img[mask, 3], alpha[mask] if isinstance(alpha, np.ndarray) else alpha)

        paint(through, COLORS['through'], 150)
        paint(self.low > 0, COLORS['low'], 230)
        # pale where several recordings looked at the place but only one saw something (it has moved since)
        once = (self.wall == 1) & (self.covered > 1)
        paint((self.wall > 0) & once, COLORS['wall'], 95)
        paint((self.wall > 0) & ~once, COLORS['wall'], 255)
        paint(unknown, COLORS['unknown'], 255)

        out = Image.fromarray(img, 'RGBA')
        draw = ImageDraw.Draw(out)
        for track in self.tracks:
            if len(track) > 1:
                a = np.array(track, dtype=float)
                col, row = self.to_cells(a[:, 0], a[:, 1])
                draw.line(list(zip(col.tolist(), row.tolist())), fill=COLORS['track'] + (200,), width=2)
        return out

    def preview(self, overlay):
        """The overlay on top of floorplan_map.png (which shows another rectangle of the map)."""
        pre = self.meta.get('preview_png')
        src = os.path.join(HERE, pre['file']) if pre else None
        if not src or not os.path.exists(src):
            return None
        base = Image.open(src).convert('RGBA')
        left, bottom, right, top = pre['extent_m']
        kx, ky = base.width / (right - left), base.height / (top - bottom)
        w, h = self.W * self.res, self.H * self.res
        box = (int(round((0 - left) * kx)), int(round((top - h) * ky)),
               int(round((w - left) * kx)), int(round((top - 0) * ky)))
        scaled = overlay.resize((box[2] - box[0], box[3] - box[1]), Image.NEAREST)
        base.alpha_composite(scaled, (box[0], box[1]))
        return base.convert('RGB')


# ---------------------------------------------------------------- the layer in floorplan.svg --------
def layer_xml(g):
    return (f'  <g\n     inkscape:groupmode="layer"\n     id="{LAYER_ID}"\n     inkscape:label="{LAYER_LABEL}"\n'
            f'     sodipodi:insensitive="true">\n'
            f'    <image\n       id="{LAYER_ID}-image"\n       x="{gm.WIN_X0:.4f}"\n       y="{gm.WIN_Y0:.4f}"\n'
            f'       width="{g.W * g.upp:.4f}"\n       height="{g.H * g.upp:.4f}"\n       preserveAspectRatio="none"\n'
            f'       style="image-rendering:pixelated"\n       xlink:href="map/scan_overlay.png" />\n  </g>\n')


LAYER_RE = re.compile(r'[ \t]*<g\s[^>]*?id="%s".*?</g>\n?' % LAYER_ID, re.S)


def install(svg_file, g):
    """Adds the layer with the linked picture on top of floorplan.svg (or renews it). Returns what was done."""
    with open(svg_file, encoding='utf-8') as f:
        src = f.read()
    had = bool(LAYER_RE.search(src))
    src = LAYER_RE.sub('', src)
    if 'xmlns:xlink=' not in src:
        i = src.index('xmlns="http://www.w3.org/2000/svg"')
        src = src[:i] + 'xmlns:xlink="http://www.w3.org/1999/xlink"\n   ' + src[i:]
    j = src.rindex('</svg>')
    src = src[:j] + layer_xml(g) + src[j:]
    with open(svg_file, 'w', encoding='utf-8', newline='\n') as f:
        f.write(src)
    return 'renewed' if had else 'added'


def uninstall(svg_file):
    with open(svg_file, encoding='utf-8') as f:
        src = f.read()
    if not LAYER_RE.search(src):
        return False
    with open(svg_file, 'w', encoding='utf-8', newline='\n') as f:
        f.write(LAYER_RE.sub('', src))
    return True


# ---------------------------------------------------------------- main ------------------------------
def combine(files, max_drive=0.0, force=False, say=lambda *a: None):
    """The recordings in one Overlay. Returns (overlay, skipped [{file, why}]). Also used by nav_editor.py."""
    ov = Overlay()
    skipped = []
    for path in files:
        name = os.path.basename(path)
        try:
            head, track, pts = read_recording(path, max_drive)
        except (OSError, ValueError) as error:
            skipped.append(dict(file=name, why=str(error)))
            continue
        if old_geometry(head):
            skipped.append(dict(file=name, why=old_geometry(head)))
            continue
        crc = head.get('nav_crc')
        if crc and crc != ov.nav_crc and not force:
            skipped.append(dict(file=name, why='recorded with another map on the robot (the homebase may have moved); '
                                               'use --force to take it anyway'))
            continue
        ov.add(name, track, pts)
        say(f'  {name}: {len(track)} frames, {len(pts)} points')
    return ov, skipped


def build(files, max_drive=0.0, tolerance=TOLERANCE_M, force=False, quiet=False):
    """Combine the recordings and write the pictures and the report. Returns the report (dict)."""
    say = (lambda *a: None) if quiet else print
    ov, skipped = combine(files, max_drive, force, say)

    unknown, through, unknown_list, through_list = ov.differences(tolerance)
    overlay = ov.render(unknown, through)
    overlay.save(OVERLAY)
    preview = ov.preview(overlay)
    if preview is not None:
        preview.save(PREVIEW)

    report = dict(recordings=ov.used, skipped=skipped, max_drive_m=max_drive, tolerance_m=tolerance,
                  cells_seen=int((ov.wall > 0).sum()), unknown=unknown_list, seen_through=through_list)
    with open(REPORT, 'w', encoding='utf-8') as f:
        json.dump(report, f, indent=1)

    for s in skipped:
        say(f'  skipped {s["file"]}: {s["why"]}')
    if not ov.used:
        say('No recordings used: the overlay is empty.')
    say(f'{len(ov.used)} recording(s), {report["cells_seen"]} cells seen at wall height.')
    for title, items, hint in (
            ('UNKNOWN - something stands where the plan shows free floor (magenta):', unknown_list, ''),
            ('SEEN THROUGH - drawn in the plan, but the sensor looked through it (blue):', through_list,
             '  (normal for tables; for cabinets and walls it means: moved, gone, or the robot had drifted)')):
        say(title if items else title.split(' - ')[0] + ': none')
        for d in items[:25]:
            say(f'  x {d["x_m"]:6.2f} m  y {d["y_m"]:6.2f} m   {d["size_m"][0]:.2f} x {d["size_m"][1]:.2f} m   {d["room"]}')
        if len(items) > 25:
            say(f'  ... and {len(items) - 25} more in map/scan_report.json')
        if items and hint:
            say(hint)
    say(f'Written: {gm.show_path(OVERLAY)}' + (f', {gm.show_path(PREVIEW)}' if preview is not None else '')
        + f', {gm.show_path(REPORT)}')
    return report


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('files', nargs='*', help='recordings to use (default: all in recordings/)')
    ap.add_argument('--max-drive', type=float, default=0.0, metavar='M',
                    help='use only the first M metres the robot drove in each recording (0 = all)')
    ap.add_argument('--tolerance', type=float, default=TOLERANCE_M, metavar='M',
                    help='a point this near to something drawn belongs to it (default %(default)s m)')
    ap.add_argument('--force', action='store_true', help='also use recordings made with another map on the robot')
    ap.add_argument('--install', action='store_true', help='add the layer "ROBOT SCAN" to floorplan.svg and stop')
    ap.add_argument('--uninstall', action='store_true', help='remove that layer from floorplan.svg and stop')
    args = ap.parse_args()

    if args.uninstall:
        print('Layer removed from floorplan.svg.' if uninstall(gm.SVG_IN) else 'floorplan.svg has no such layer.')
        return 0
    if args.install:
        with open(os.path.join(MAP_DIR, 'map.json'), encoding='utf-8') as f:
            res = json.load(f)['grid']['resolution_m']
        print(f'Layer "{LAYER_LABEL}" {install(gm.SVG_IN, gm.Grid(res))} in floorplan.svg (locked, on top).')
        if not os.path.exists(OVERLAY):
            build([], quiet=True)
        return 0

    files = args.files or sorted(glob.glob(os.path.join(REC_DIR, '*.jsonl')))
    if not files:
        print(f'No recordings in {gm.show_path(REC_DIR)}/. Make one in the Robot tab ("Start recording").')
    build(files, args.max_drive, args.tolerance, args.force)
    return 0


if __name__ == '__main__':
    sys.exit(main())
